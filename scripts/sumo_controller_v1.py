#!/usr/bin/env python3
import math
import select
import sys
import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Float64, Int32MultiArray

try:
    import termios
    import tty
    HAS_TTY = sys.stdin.isatty()
except Exception:
    HAS_TTY = False

# Presets dos 4 ringues em worlds/arena_treinos.world:
# (nome_ringue, robo_x, robo_y, robo_yaw, alvo_model, alvo_x, alvo_y)
RING_PRESETS = {
    "1": ("Ringue 1 (Ø 77 cm - Oficial Mini-Sumo)", -0.14, 0.00, 0.0, "alvo_dojo_1", 0.12, 0.16),
    "2": ("Ringue 2 (Ø 55 cm - Compacto)",          -0.10, 2.20, 0.0, "alvo_dojo_2", 0.09, 2.15),
    "3": ("Ringue 3 (Ø 105 cm - Intermediario)",    -0.18, -2.30, 0.0, "alvo_dojo_3", -0.15, -2.62),
    "4": ("Ringue 4 (Ø 154 cm - Grande 3kg)",        2.36, 0.00, 0.0, "alvo_dojo_4", 2.12, 0.35),
}

BANNER = """
====================================================================
   CONTROLADOR CONVENCIONAL — MODO 1 (Busca + Borda 150° + Ataque)
====================================================================
Comportamento:
  - BUSCA        : Anda devagar (0.20 m/s) procurando oponente
  - EVASAO_BORDA : Recuo curto de seguranca + giro de 150° na borda
  - ALINHAR      : Gira ate alinhar o oponente no sensor central
  - ATACAR       : Avanca com tudo (0.80 m/s) mantendo alinhamento

Atalhos ao vivo (no mapa arena_treinos.world):
  1 / 2 / 3 / 4 : Teleporta robo + reseta caixa 500g no Ringue 1..4
  r             : Reseta o ringue atual (robo + caixa 500g)
  b             : Alterna bandeiras (levantadas 0° <-> abertas 90°)
  p             : Pausa / Retoma o controlador
  q             : Para o robo e encerra
====================================================================
"""


class SumoControllerV1:
    WHEEL_RADIUS = 0.016
    WHEEL_SEPARATION = 0.082
    TURN_150_RAD = math.radians(150.0)
    SLIP_COMPENSATION = 1.06  # Compensa leve micro-slip das rodas no giro rapido

    def __init__(self):
        self.ns = rospy.get_param("~robot_ns", "sumo1").strip("/")

        # Parametros cinematicos do Modo 1
        self.v_search = rospy.get_param("~v_search", 0.20)
        self.v_attack = rospy.get_param("~v_attack", 0.68)
        self.v_reverse = rospy.get_param("~v_reverse", -0.48)
        self.w_border = rospy.get_param("~w_border", 4.6)
        self.w_align_fast = rospy.get_param("~w_align_fast", 5.2)
        self.w_align_fine = rospy.get_param("~w_align_fine", 3.4)
        self.detect_range = rospy.get_param("~detect_range", 0.72)
        self.reverse_time = rospy.get_param("~reverse_time", 0.30)

        # Estado sensorial: [FL, FC, FR, SL, SR] e [FL, FR, RL, RR]
        self.opp = [0.80] * 5
        self.border = [0] * 4
        self.wheel_pos = None  # (pos_esq, pos_dir)

        # Maquina de estados
        self.paused = False
        self.current_ring = "1"
        self.flags_down = False
        self.state = "BUSCA"
        self.state_start = rospy.Time.now()
        self.turn_dir = 1.0  # +1 = esquerda (+Z), -1 = direita (-Z)
        self.turn_accum = 0.0
        self.last_seen_dir = 0.0
        self.last_seen_time = rospy.Time(0)

        self.pub_vel = rospy.Publisher(f"/{self.ns}/cmd_vel", Twist, queue_size=5)
        self.pub_flags = rospy.Publisher(f"/{self.ns}/flags/both", Float64, queue_size=5)

        rospy.Subscriber(f"/{self.ns}/opponent_sensors", Float32MultiArray, self.opp_cb, queue_size=1)
        rospy.Subscriber(f"/{self.ns}/border_sensors", Int32MultiArray, self.border_cb, queue_size=1)
        rospy.Subscriber(f"/{self.ns}/joint_states", JointState, self.joint_cb, queue_size=1)

        self.set_model_srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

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

    def set_state(self, new_state: str):
        if self.state != new_state:
            rospy.loginfo("[%s] %s -> %s", self.ns, self.state, new_state)
            self.state = new_state
            self.state_start = rospy.Time.now()
            if new_state == "BORDA_GIRO_150":
                self.turn_accum = 0.0

    def switch_ring(self, ring_key: str):
        if ring_key not in RING_PRESETS:
            return
        self.current_ring = ring_key
        label, rx, ry, ryaw, box_name, bx, by = RING_PRESETS[ring_key]
        self.pub_vel.publish(Twist())
        self.last_seen_dir = 0.0
        self.set_state("BUSCA")

        try:
            # Reposiciona o robo
            r_state = ModelState()
            r_state.model_name = self.ns
            r_state.pose.position.x = rx
            r_state.pose.position.y = ry
            r_state.pose.position.z = 0.004
            r_state.pose.orientation.z = math.sin(ryaw / 2.0)
            r_state.pose.orientation.w = math.cos(ryaw / 2.0)
            self.set_model_srv(r_state)

            # Reposiciona a caixa de 500g daquele ringue
            b_state = ModelState()
            b_state.model_name = box_name
            b_state.pose.position.x = bx
            b_state.pose.position.y = by
            b_state.pose.position.z = 0.052
            b_state.pose.orientation.w = 1.0
            self.set_model_srv(b_state)
            print(f"\n>>> Arena ativa: {label} (robo e {box_name} resetados)")
        except rospy.ServiceException as exc:
            rospy.logwarn("Falha ao reposicionar no Gazebo: %s", exc)

    def state_elapsed(self) -> float:
        return (rospy.Time.now() - self.state_start).to_sec()

    def step(self):
        if self.paused:
            self.pub_vel.publish(Twist())
            return

        now = rospy.Time.now()
        fl_b, fr_b, rl_b, rr_b = self.border
        fl_d, fc_d, fr_d, sl_d, sr_d = self.opp

        twist = Twist()

        # ---------------------------------------------------------------------
        # 1) PRIORIDADE MAXIMA: Borda branca frontal detectada -> Recuo + 150°
        # ---------------------------------------------------------------------
        if (fl_b or fr_b) and self.state not in ("BORDA_RECUO", "BORDA_GIRO_150"):
            # Se tocou primeiro na esquerda, gira 150° para a direita (-1), e vice-versa
            self.turn_dir = -1.0 if (fl_b and not fr_b) else 1.0
            self.last_seen_dir = 0.0
            self.set_state("BORDA_RECUO")

        if self.state == "BORDA_RECUO":
            dt_recuo = self.state_elapsed()
            # Nos primeiros 0.20s ignora RL/RR (que poderiam cruzar a mesma borda frontal na frenagem)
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
            # Se a traseira encostar na borda durante o giro, avanca levemente girando
            if rl_b or rr_b:
                twist.linear.x = 0.15
            twist.angular.z = self.turn_dir * self.w_border
            if self.turn_accum >= target_rad or dt_giro >= max_turn_time:
                self.set_state("BUSCA")
            else:
                self.pub_vel.publish(twist)
                return

        # Protecao rapida caso apenas a traseira toque na borda
        if rl_b or rr_b:
            twist.linear.x = 0.30
            self.pub_vel.publish(twist)
            return

        # ---------------------------------------------------------------------
        # 2) DETECCAO DE OPONENTE: Alinhar com sensor central (FC) e Atacar!
        # ---------------------------------------------------------------------
        see_fc = fc_d < self.detect_range
        see_fl = fl_d < self.detect_range
        see_fr = fr_d < self.detect_range
        see_sl = sl_d < self.detect_range
        see_sr = sr_d < self.detect_range

        if see_fc:
            # Oponente alinhado no sensor central -> ATACAR COM TUDO!
            self.set_state("ATACAR")
            self.last_seen_dir = 0.0
            twist.linear.x = self.v_attack
            # Micro-correcao proporcional caso FL ou FR tambem vejam o alvo
            corr = 0.0
            if see_fl and not see_fr:
                corr = 1.2
            elif see_fr and not see_fl:
                corr = -1.2
            twist.angular.z = corr
            self.pub_vel.publish(twist)
            return

        if see_fl or see_fr or see_sl or see_sr:
            self.set_state("ALINHAR")
            # Escolhe o lado onde o oponente esta mais proximo
            left_min = min(fl_d if see_fl else 9.9, sl_d if see_sl else 9.9)
            right_min = min(fr_d if see_fr else 9.9, sr_d if see_sr else 9.9)
            self.last_seen_dir = 1.0 if left_min <= right_min else -1.0
            self.last_seen_time = now

            if (self.last_seen_dir > 0 and see_fl) or (self.last_seen_dir < 0 and see_fr):
                # Quase alinhado (15° da frente): gira fino avancando devagar
                twist.linear.x = 0.12
                twist.angular.z = self.last_seen_dir * self.w_align_fine
            else:
                # Detectado na lateral (90°): gira rapido no proprio eixo
                twist.linear.x = 0.0
                twist.angular.z = self.last_seen_dir * self.w_align_fast
            self.pub_vel.publish(twist)
            return

        # Memoria curta de giro (~0.45s) para vencer o arco cego entre o sensor lateral (90°) e frontal (15°)
        if self.last_seen_dir != 0.0 and (now - self.last_seen_time).to_sec() < 0.45:
            self.set_state("ALINHAR")
            twist.linear.x = 0.0
            twist.angular.z = self.last_seen_dir * self.w_align_fast
            self.pub_vel.publish(twist)
            return
        self.last_seen_dir = 0.0

        # ---------------------------------------------------------------------
        # 3) MODO PADRAO: Anda devagar pelo ringue procurando o oponente
        # ---------------------------------------------------------------------
        self.set_state("BUSCA")
        twist.linear.x = self.v_search
        twist.angular.z = 0.0
        self.pub_vel.publish(twist)

    def stop(self):
        self.pub_vel.publish(Twist())


def poll_key(settings):
    if not HAS_TTY or settings is None:
        return ""
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
    key = sys.stdin.read(1) if rlist else ""
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main():
    rospy.init_node("sumo_controller_v1")
    ctrl = SumoControllerV1()
    settings = termios.tcgetattr(sys.stdin) if HAS_TTY else None
    if HAS_TTY:
        print(BANNER)

    rate = rospy.Rate(50)
    try:
        while not rospy.is_shutdown():
            key = poll_key(settings)
            if key:
                k = key.lower()
                if k in ("1", "2", "3", "4"):
                    ctrl.switch_ring(k)
                elif k == "r":
                    ctrl.switch_ring(ctrl.current_ring)
                elif k == "b":
                    ctrl.flags_down = not ctrl.flags_down
                    ctrl.pub_flags.publish(Float64(math.pi / 2 if ctrl.flags_down else 0.0))
                    print(f"\n>>> Bandeiras: {'ABERTAS (90°)' if ctrl.flags_down else 'LEVANTADAS (0°)'}")
                elif k == "p":
                    ctrl.paused = not ctrl.paused
                    print(f"\n>>> Controlador: {'PAUSADO' if ctrl.paused else 'ATIVO'}")
                elif k in ("q", "\x03"):
                    break
            ctrl.step()
            rate.sleep()
    finally:
        ctrl.stop()
        if HAS_TTY and settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
