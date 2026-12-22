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
        self.poses = {}
        self.bots = {
            "sumo1": RobotTelemetry("sumo1"),
            "sumo2": RobotTelemetry("sumo2"),
        }
        self.winner_banner = ""

        rospy.Subscriber("/sumo_arena/active_ring", String, self.ring_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/command", String, self.cmd_cb, queue_size=5)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)

    def ring_cb(self, msg: String):
        if msg.data in RINGS:
            self.active_ring = msg.data
            self.winner_banner = ""

    def cmd_cb(self, msg: String):
        if msg.data in ("start", "reset"):
            self.winner_banner = ""

    def models_cb(self, msg: ModelStates):
        poses = {}
        for idx, name in enumerate(msg.name):
            p = msg.pose[idx].position
            poses[name] = (p.x, p.y, p.z)
        self.poses = poses

        # Auto-detecta em qual ringue o sumo1 esta caso trocado sem painel
        if "sumo1" in poses:
            sx, sy, _ = poses["sumo1"]
            best_id = min(
                RINGS.keys(),
                key=lambda k: math.hypot(sx - RINGS[k][1], sy - RINGS[k][2]),
            )
            if math.hypot(sx - RINGS[best_id][1], sy - RINGS[best_id][2]) < 1.1:
                self.active_ring = best_id

    def render(self):
        r_name, cx, cy, r_ext, box_name = RINGS[self.active_ring]
        lines = [
            "\033[2J\033[H======================================================================",
            f"   MONITOR EM TEMPO REAL — ROBO SUMO ROS  |  {r_name} (r_max={r_ext:.3f}m)",
            "======================================================================",
        ]

        out_status = {}
        for bot_name in ("sumo1", "sumo2"):
            if bot_name not in self.poses:
                continue
            x, y, _ = self.poses[bot_name]
            dist_c = math.hypot(x - cx, y - cy)
            is_out = dist_c > r_ext
            out_status[bot_name] = is_out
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

        if "sumo2" not in self.poses and box_name in self.poses:
            bx, by, _ = self.poses[box_name]
            b_dist = math.hypot(bx - cx, by - cy)
            b_out = b_dist > r_ext
            out_status[box_name] = b_out
            lines.append(
                f"[{box_name.upper()} (500g)] Pos: ({bx:+.2f}, {by:+.2f}) r={b_dist:.3f}m -> "
                + ("EXPULSA DO RINGUE! [ALVO DERRUBADO]" if b_out else "DENTRO DO RINGUE")
            )
            lines.append("----------------------------------------------------------------------")

        # Registra primeiro a sair como perdedor do round
        if not self.winner_banner:
            if out_status.get("sumo1") and not out_status.get("sumo2", False):
                if "sumo2" in out_status:
                    self.winner_banner = "RESULTADO DO ROUND: SUMO2 VENCEU! (sumo1 saiu primeiro)"
                else:
                    self.winner_banner = "ALERTA: sumo1 saiu do ringue!"
            elif out_status.get("sumo2") and not out_status.get("sumo1", False):
                self.winner_banner = "RESULTADO DO ROUND: SUMO1 VENCEU! (sumo2 saiu primeiro)"
            elif out_status.get(box_name):
                self.winner_banner = f"RESULTADO DO TREINO: {box_name} EXPULSA COM SUCESSO!"

        if self.winner_banner:
            lines.append(f">>> {self.winner_banner}")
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
