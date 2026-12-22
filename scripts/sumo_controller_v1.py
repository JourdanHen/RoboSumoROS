#!/usr/bin/env python3
import math
import select
import sys
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Float64, Int32MultiArray, String

try:
    import termios
    import tty
    HAS_TTY = sys.stdin.isatty()
except Exception:
    HAS_TTY = False

STANDALONE_HELP = """
====================================================================
   CONTROLADOR CONVENCIONAL — MODO 1 (Execucao Direta)
====================================================================
Teclas neste terminal (sem precisar apertar Enter):
  s : Liga / Pausa o robo
  b : Abre / Fecha as bandeiras (90° <-> 0°)
  q : Para o robo e encerra

DICA: Para controlar 2 robos ao mesmo tempo e trocar de ringue use:
  rosrun robo_sumo sumo_arena.py
E para acompanhar sensores/estados em outro terminal use:
  rosrun robo_sumo sumo_monitor.py
====================================================================
"""


class SumoControllerV1:
    """
    Modo 1 do Controlador Convencional:
      - BUSCA          : Anda devagar pelo ringue procurando o oponente.
      - BORDA_RECUO    : Recuo curto ao tocar na borda branca.
      - BORDA_GIRO_150 : Gira 150 graus pelos encoders das rodas e volta a buscar.
      - ALINHAR        : Gira ate alinhar o oponente no sensor central (FC).
      - ATACAR         : Avanca com potencia maxima mantendo alinhamento.
    """

    WHEEL_RADIUS = 0.016
    WHEEL_SEPARATION = 0.082
    TURN_150_RAD = math.radians(150.0)
    SLIP_COMPENSATION = 1.06

    def __init__(self):
        self.ns = rospy.get_param("~robot_ns", "sumo1").strip("/")
        auto_start = rospy.get_param("~auto_start", True)
        self.interactive_keys = rospy.get_param("~interactive_keys", True)

        self.v_search = rospy.get_param("~v_search", 0.20)
        self.v_attack = rospy.get_param("~v_attack", 0.68)
        self.v_reverse = rospy.get_param("~v_reverse", -0.48)
        self.w_border = rospy.get_param("~w_border", 4.6)
        self.w_align_fast = rospy.get_param("~w_align_fast", 5.2)
        self.w_align_fine = rospy.get_param("~w_align_fine", 3.4)
        self.detect_range = rospy.get_param("~detect_range", 0.72)
        self.reverse_time = rospy.get_param("~reverse_time", 0.30)

        self.opp = [0.80] * 5
        self.border = [0] * 4
        self.wheel_pos = None

        self.active = bool(auto_start)
        self.flags_down = False
        self.state = "BUSCA" if self.active else "PARADO"
        self.state_start = rospy.Time.now()
        self.turn_dir = 1.0
        self.turn_accum = 0.0
        self.last_seen_dir = 0.0
        self.last_seen_time = rospy.Time(0)

        self.pub_vel = rospy.Publisher(f"/{self.ns}/cmd_vel", Twist, queue_size=5)
        self.pub_flags = rospy.Publisher(f"/{self.ns}/flags/both", Float64, queue_size=5)
        self.pub_state = rospy.Publisher(
            f"/{self.ns}/controller_state", String, queue_size=5, latch=True
        )
        self.pub_state.publish(String(self.state))

        rospy.Subscriber(
            f"/{self.ns}/opponent_sensors", Float32MultiArray, self.opp_cb, queue_size=1
        )
        rospy.Subscriber(
            f"/{self.ns}/border_sensors", Int32MultiArray, self.border_cb, queue_size=1
        )
        rospy.Subscriber(
            f"/{self.ns}/joint_states", JointState, self.joint_cb, queue_size=1
        )
        # Canal global da arena para ligar/pausar/resetar os 2 robos ao mesmo tempo!
        rospy.Subscriber("/sumo_arena/command", String, self.arena_cmd_cb, queue_size=10)

    def opp_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 5:
            self.opp = list(msg.data[:5])

    def border_cb(self, msg: Int32MultiArray):
        if len(msg.data) >= 4:
            self.border = list(msg.data[:4])

    def joint_cb(self, msg: JointState):
        try:
            idx_l = msg.name.index("joint_roda_esquerda")
            idx_r = msg.name.index("joint_roda_direita")
        except ValueError:
            return
        new_pos = (msg.position[idx_l], msg.position[idx_r])
        if self.wheel_pos is not None and self.state == "BORDA_GIRO_150":
            dl = new_pos[0] - self.wheel_pos[0]
            dr = new_pos[1] - self.wheel_pos[1]
            dyaw = abs((self.WHEEL_RADIUS / self.WHEEL_SEPARATION) * (dr - dl))
            self.turn_accum += dyaw
        self.wheel_pos = new_pos

    def arena_cmd_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == "start":
            self.set_active(True)
        elif cmd in ("pause", "stop"):
            self.set_active(False)
        elif cmd == "toggle":
            self.set_active(not self.active)
        elif cmd == "reset":
            self.set_active(False)
        elif cmd == "flags_toggle":
            self.toggle_flags()
        elif cmd == "flags_up":
            self.flags_down = False
            self.pub_flags.publish(Float64(0.0))
        elif cmd == "flags_down":
            self.flags_down = True
            self.pub_flags.publish(Float64(math.pi / 2.0))

    def set_active(self, enable: bool):
        self.active = enable
        self.last_seen_dir = 0.0
        self.turn_accum = 0.0
        if not enable:
            self.pub_vel.publish(Twist())
            self.set_state("PARADO")
        else:
            self.set_state("BUSCA")

    def toggle_flags(self):
        self.flags_down = not self.flags_down
        self.pub_flags.publish(Float64(math.pi / 2.0 if self.flags_down else 0.0))

    def set_state(self, new_state: str):
        if self.state != new_state:
            self.state = new_state
            self.state_start = rospy.Time.now()
            if new_state == "BORDA_GIRO_150":
                self.turn_accum = 0.0
            self.pub_state.publish(String(self.state))

    def state_elapsed(self) -> float:
        return (rospy.Time.now() - self.state_start).to_sec()

    def step(self):
        if not self.active:
            self.pub_vel.publish(Twist())
            return

        now = rospy.Time.now()
        fl_b, fr_b, rl_b, rr_b = self.border
        fl_d, fc_d, fr_d, sl_d, sr_d = self.opp
        twist = Twist()

        # 1) Borda branca frontal -> recuo curto + giro de 150 graus
        if (fl_b or fr_b) and self.state not in ("BORDA_RECUO", "BORDA_GIRO_150"):
            self.turn_dir = -1.0 if (fl_b and not fr_b) else 1.0
            self.last_seen_dir = 0.0
            self.set_state("BORDA_RECUO")

        if self.state == "BORDA_RECUO":
            dt_recuo = self.state_elapsed()
            hit_opposite_back = dt_recuo > 0.20 and (rl_b or rr_b)
            if hit_opposite_back or dt_recuo >= self.reverse_time:
                self.set_state("BORDA_GIRO_150")
            else:
                twist.linear.x = self.v_reverse
                self.pub_vel.publish(twist)
                return

        if self.state == "BORDA_GIRO_150":
            dt_giro = self.state_elapsed()
            target_rad = self.TURN_150_RAD * self.SLIP_COMPENSATION
            max_turn_time = (target_rad / self.w_border) + 0.25
            if rl_b or rr_b:
                twist.linear.x = 0.15
            twist.angular.z = self.turn_dir * self.w_border
            if self.turn_accum >= target_rad or dt_giro >= max_turn_time:
                self.set_state("BUSCA")
            else:
                self.pub_vel.publish(twist)
                return

        if rl_b or rr_b:
            twist.linear.x = 0.30
            self.pub_vel.publish(twist)
            return

        # 2) Deteccao do oponente -> alinhar com sensor central (FC) e atacar com tudo
        see_fc = fc_d < self.detect_range
        see_fl = fl_d < self.detect_range
        see_fr = fr_d < self.detect_range
        see_sl = sl_d < self.detect_range
        see_sr = sr_d < self.detect_range

        if see_fc:
            self.set_state("ATACAR")
            self.last_seen_dir = 0.0
            twist.linear.x = self.v_attack
            if see_fl and not see_fr:
                twist.angular.z = 1.2
            elif see_fr and not see_fl:
                twist.angular.z = -1.2
            self.pub_vel.publish(twist)
            return

        if see_fl or see_fr or see_sl or see_sr:
            self.set_state("ALINHAR")
            left_min = min(fl_d if see_fl else 9.9, sl_d if see_sl else 9.9)
            right_min = min(fr_d if see_fr else 9.9, sr_d if see_sr else 9.9)
            self.last_seen_dir = 1.0 if left_min <= right_min else -1.0
            self.last_seen_time = now

            if (self.last_seen_dir > 0 and see_fl) or (self.last_seen_dir < 0 and see_fr):
                twist.linear.x = 0.12
                twist.angular.z = self.last_seen_dir * self.w_align_fine
            else:
                twist.linear.x = 0.0
                twist.angular.z = self.last_seen_dir * self.w_align_fast
            self.pub_vel.publish(twist)
            return

        if self.last_seen_dir != 0.0 and (now - self.last_seen_time).to_sec() < 0.45:
            self.set_state("ALINHAR")
            twist.angular.z = self.last_seen_dir * self.w_align_fast
            self.pub_vel.publish(twist)
            return
        self.last_seen_dir = 0.0

        # 3) Busca lenta pelo ringue
        self.set_state("BUSCA")
        twist.linear.x = self.v_search
        self.pub_vel.publish(twist)

    def stop(self):
        self.pub_vel.publish(Twist())


def main():
    rospy.init_node("sumo_controller_v1")
    ctrl = SumoControllerV1()

    use_tty = HAS_TTY and ctrl.interactive_keys
    settings = None
    if use_tty:
        settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        print(STANDALONE_HELP)
        print(f"[{ctrl.ns}] Estado inicial: {ctrl.state}")

    rate = rospy.Rate(50)
    try:
        while not rospy.is_shutdown():
            if use_tty and select.select([sys.stdin], [], [], 0.0)[0]:
                k = sys.stdin.read(1).lower()
                if k == "s":
                    ctrl.set_active(not ctrl.active)
                    print(f"[{ctrl.ns}] {'ATIVADO' if ctrl.active else 'PAUSADO'}")
                elif k == "b":
                    ctrl.toggle_flags()
                    print(f"[{ctrl.ns}] Bandeiras: {'ABERTAS (90°)' if ctrl.flags_down else 'LEVANTADAS (0°)'}")
                elif k in ("q", "\x03"):
                    break
            ctrl.step()
            rate.sleep()
    finally:
        ctrl.stop()
        if use_tty and settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
