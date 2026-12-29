#!/usr/bin/env python3
import math
import socket
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray, String

# Mascara oficial de botoes XInput (wButtons)
BTN_START = 0x0010
BTN_BACK  = 0x0020
BTN_LB    = 0x0100
BTN_RB    = 0x0200
BTN_A     = 0x1000
BTN_Y     = 0x8000


class XboxRosReceiver:
    """
    Recebe pacotes UDP do script Windows (tools/xbox_bridge_windows.ps1) na porta 9876
    e publica:
      - /xbox/cmd_vel       (Twist: RT frente, LT re, Analogico X direcao / giro no eixo)
      - /xbox/flags         (Float32MultiArray: [bandeira_esq_rad, bandeira_dir_rad])
      - /sumo_arena/command ('start' no Start, 'reset' no Back)
    """

    HALF_PI = math.pi / 2.0

    def __init__(self):
        self.port = int(rospy.get_param("~port", 9876))
        self.v_fwd_max = float(rospy.get_param("~v_fwd_max", 0.72))
        self.v_rev_max = float(rospy.get_param("~v_rev_max", 0.55))
        self.w_max = float(rospy.get_param("~w_max", 5.5))
        self.deadzone = float(rospy.get_param("~deadzone", 0.15))

        self.prev_buttons = 0
        self.flag_l_down = False
        self.flag_r_down = False

        self.pub_vel = rospy.Publisher("/xbox/cmd_vel", Twist, queue_size=5)
        self.pub_flags = rospy.Publisher("/xbox/flags", Float32MultiArray, queue_size=5, latch=True)
        self.pub_arena = rospy.Publisher("/sumo_arena/command", String, queue_size=5)
        self.pub_xbox_reset = rospy.Publisher("/sumo_arena/xbox_reset", String, queue_size=5)

        self.pub_flags.publish(Float32MultiArray(data=[0.0, 0.0]))

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", self.port))
        self.sock.settimeout(0.05)

        rospy.loginfo("[xbox_ros_receiver] Escutando controle Xbox via UDP na porta %d", self.port)

    def _apply_deadzone(self, val: float) -> float:
        if abs(val) < self.deadzone:
            return 0.0
        sign = 1.0 if val > 0 else -1.0
        return sign * (abs(val) - self.deadzone) / (1.0 - self.deadzone)

    def spin(self):
        while not rospy.is_shutdown():
            try:
                data, _addr = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                parts = data.decode("ascii").strip().split(",")
                rt = int(parts[0])       # 0..255
                lt = int(parts[1])       # 0..255
                lx_raw = int(parts[2])   # -32768..32767
                buttons = int(parts[3])  # bitmask XInput
            except Exception:
                continue

            # 1) Movimentacao: RT frente, LT re, Analogico X direcao (sozinho gira no proprio eixo!)
            rt_norm = rt / 255.0 if rt > 10 else 0.0
            lt_norm = lt / 255.0 if lt > 10 else 0.0
            lx_norm = self._apply_deadzone(max(-1.0, min(1.0, lx_raw / 32767.0)))

            twist = Twist()
            twist.linear.x = rt_norm * self.v_fwd_max - lt_norm * self.v_rev_max
            # Esquerda no analogico (lx < 0) -> angular.z positivo (+Z = giro anti-horario/esquerda)
            twist.angular.z = -lx_norm * self.w_max
            self.pub_vel.publish(twist)

            # 2) Borda de subida dos botoes (dispara 1x por clique)
            pressed = buttons & (~self.prev_buttons)
            self.prev_buttons = buttons

            flags_changed = False
            if pressed & BTN_LB:
                self.flag_l_down = not self.flag_l_down
                flags_changed = True
            if pressed & BTN_RB:
                self.flag_r_down = not self.flag_r_down
                flags_changed = True
            if pressed & (BTN_A | BTN_Y):
                target = not (self.flag_l_down and self.flag_r_down)
                self.flag_l_down = target
                self.flag_r_down = target
                flags_changed = True

            if flags_changed:
                self.pub_flags.publish(
                    Float32MultiArray(
                        data=[
                            self.HALF_PI if self.flag_l_down else 0.0,
                            self.HALF_PI if self.flag_r_down else 0.0,
                        ]
                    )
                )

            if pressed & BTN_START:
                self.pub_arena.publish(String("start"))
            if pressed & BTN_BACK:
                self.flag_l_down = False
                self.flag_r_down = False
                self.pub_flags.publish(Float32MultiArray(data=[0.0, 0.0]))
                self.pub_arena.publish(String("reset"))
                self.pub_xbox_reset.publish(String("reset"))

        self.sock.close()


if __name__ == "__main__":
    rospy.init_node("xbox_ros_receiver")
    XboxRosReceiver().spin()
