#!/usr/bin/env python3
import math
import sys
import rospy
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Int32MultiArray, String

RINGS = {
    "1": ("Ringue 1 (Ø 77 cm)",  0.00,  0.00, 0.385, "alvo_dojo_1"),
    "2": ("Ringue 2 (Ø 55 cm)",  0.00,  2.20, 0.275, "alvo_dojo_2"),
    "3": ("Ringue 3 (Ø 105 cm)", 0.00, -2.30, 0.525, "alvo_dojo_3"),
    "4": ("Ringue 4 (Ø 154 cm)", 2.60,  0.00, 0.770, "alvo_dojo_4"),
}


class RobotTelemetry:
    def __init__(self, ns: str):
        self.ns = ns
        self.strategy = "padrao"
        self.state = "---"
        self.opp = [0.80] * 5
        self.border = [0] * 4
        self.flags_deg = (0.0, 0.0)

        rospy.Subscriber(f"/{ns}/active_strategy", String, self.strat_cb, queue_size=1)
        rospy.Subscriber(f"/{ns}/controller_state", String, self.state_cb, queue_size=1)
        rospy.Subscriber(f"/{ns}/opponent_sensors", Float32MultiArray, self.opp_cb, queue_size=1)
        rospy.Subscriber(f"/{ns}/border_sensors", Int32MultiArray, self.brd_cb, queue_size=1)
        rospy.Subscriber(f"/{ns}/joint_states", JointState, self.joint_cb, queue_size=1)

    def strat_cb(self, msg: String):
        self.strategy = msg.data

    def state_cb(self, msg: String):
        self.state = msg.data

    def opp_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 5:
            self.opp = list(msg.data[:5])

    def brd_cb(self, msg: Int32MultiArray):
        if len(msg.data) >= 4:
            self.border = list(msg.data[:4])

    def joint_cb(self, msg: JointState):
        try:
            il = msg.name.index("joint_bandeira_esquerda")
            ir = msg.name.index("joint_bandeira_direita")
            self.flags_deg = (math.degrees(msg.position[il]), math.degrees(msg.position[ir]))
        except ValueError:
            pass


class SumoMonitor:
    def __init__(self):
        self.active_ring = "1"
        self.mode = "duelo"
        self.match_status = "AGUARDANDO LARGADA | Placar: SUMO1 [0] x [0] SUMO2"
        self.poses = {}
        self.bots = {
            "sumo1": RobotTelemetry("sumo1"),
            "sumo2": RobotTelemetry("sumo2"),
        }

        rospy.Subscriber("/sumo_arena/active_ring", String, self.ring_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/mode", String, self.mode_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/match_status", String, self.status_cb, queue_size=5)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)

    def ring_cb(self, msg: String):
        if msg.data in RINGS:
            self.active_ring = msg.data

    def mode_cb(self, msg: String):
        self.mode = msg.data.strip().lower()

    def status_cb(self, msg: String):
        self.match_status = msg.data

    def models_cb(self, msg: ModelStates):
        self.poses = {
            name: (msg.pose[idx].position.x, msg.pose[idx].position.y, msg.pose[idx].position.z)
            for idx, name in enumerate(msg.name)
        }

    def render(self):
        r_name, cx, cy, r_ext, box_name = RINGS[self.active_ring]
        lines = [
            "\033[2J\033[H======================================================================",
            f"   MONITOR EM TEMPO REAL — ROBO SUMO ROS  |  {r_name} (r_max={r_ext:.3f}m)",
            f"   {self.match_status}",
            "======================================================================",
        ]

        bots_to_show = ("sumo1", "sumo2") if self.mode == "duelo" else ("sumo1",)
        for bot_name in bots_to_show:
            if bot_name not in self.poses:
                continue
            x, y, _ = self.poses[bot_name]
            dist_c = math.hypot(x - cx, y - cy)
            is_out = dist_c > (r_ext + 0.035)
            t = self.bots[bot_name]
            ring_tag = "FORA DO RINGUE! [DERROTA]" if is_out else "DENTRO"
            opp_s = " ".join(
                f"{lbl}:{val:.2f}m"
                for lbl, val in zip(("FL", "FC", "FR", "SL", "SR"), t.opp)
            )
            lines.append(
                f"[{bot_name.upper()} | Estrategia: {t.strategy.upper():11s}] Estado: {t.state:16s} | r={dist_c:.3f}m -> {ring_tag}"
            )
            lines.append(f"   Posicao  : ({x:+.2f}, {y:+.2f})  |  Oponente: {opp_s}")
            lines.append(f"   Borda    : FL={t.border[0]} FR={t.border[1]} RL={t.border[2]} RR={t.border[3]}  |  Bandeiras: Esq={t.flags_deg[0]:4.0f}° Dir={t.flags_deg[1]:4.0f}°")
            lines.append("----------------------------------------------------------------------")

        if (self.mode == "caixa" or "sumo2" not in self.poses) and box_name in self.poses:
            bx, by, _ = self.poses[box_name]
            b_dist = math.hypot(bx - cx, by - cy)
            b_out = b_dist > (r_ext + 0.040)
            lines.append(
                f"[{box_name.upper()} (500g)] Pos: ({bx:+.2f}, {by:+.2f}) r={b_dist:.3f}m -> "
                + ("EXPULSA DO RINGUE! [ALVO DERRUBADO]" if b_out else "DENTRO DO RINGUE")
            )
            lines.append("----------------------------------------------------------------------")

        lines.append("(Ctrl+C para fechar o monitor)")
        sys.stdout.write("\n".join(lines) + "\n")
        sys.stdout.flush()


def main():
    rospy.init_node("sumo_monitor", anonymous=True)
    mon = SumoMonitor()
    rate = rospy.Rate(10)
    try:
        while not rospy.is_shutdown():
            mon.render()
            rate.sleep()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
