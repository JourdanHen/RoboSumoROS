#!/usr/bin/env python3
import math
import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import String

# (nome, cx, cy, r_ext, alvo_box_name)
RINGS = {
    "1": ("Ringue 1 (Ø 77 cm)",  0.00,  0.00, 0.385, "alvo_dojo_1"),
    "2": ("Ringue 2 (Ø 55 cm)",  0.00,  2.20, 0.275, "alvo_dojo_2"),
    "3": ("Ringue 3 (Ø 105 cm)", 0.00, -2.30, 0.525, "alvo_dojo_3"),
    "4": ("Ringue 4 (Ø 154 cm)", 2.60,  0.00, 0.770, "alvo_dojo_4"),
}


class SumoReferee:
    """
    Juiz automatico da arena:
    - Monitora a posicao dos robos (e da caixa no modo treino) em relacao ao ringue ativo.
    - Assim que um robo sai das delimitacoes do ringue (r > r_ext + margem), envia
      imediatamente '/sumo_arena/command = finish' para PARAR OS DOIS ROBOS NA HORA
      e contabiliza o placar oficial.
    """

    KO_MARGIN_ROBOT = 0.035  # Centro passou 3.5 cm alem da borda branca externa
    KO_MARGIN_BOX = 0.040

    def __init__(self):
        init_ring = str(rospy.get_param("~initial_ring", "4"))
        self.active_ring = init_ring if init_ring in RINGS else "1"
        self.mode = str(rospy.get_param("~initial_mode", "duelo")).strip().lower()
        self.round_live = bool(rospy.get_param("~auto_start", False))

        self.score1 = 0
        self.score2 = 0
        self.poses = {}
        self.last_result = "AGUARDANDO LARGADA" if not self.round_live else "EM LUTA!"

        self.pub_cmd = rospy.Publisher("/sumo_arena/command", String, queue_size=10)
        self.pub_ring = rospy.Publisher(
            "/sumo_arena/active_ring", String, queue_size=5, latch=True
        )
        self.pub_mode = rospy.Publisher(
            "/sumo_arena/mode", String, queue_size=5, latch=True
        )
        self.pub_status = rospy.Publisher(
            "/sumo_arena/match_status", String, queue_size=5, latch=True
        )

        self.pub_ring.publish(String(self.active_ring))
        self.pub_mode.publish(String(self.mode))
        self.publish_status()

        rospy.Subscriber("/sumo_arena/active_ring", String, self.ring_cb, queue_size=5)
        rospy.Subscriber("/sumo_arena/mode", String, self.mode_cb, queue_size=5)
        rospy.Subscriber("/sumo_arena/command", String, self.cmd_cb, queue_size=10)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)

    def publish_status(self):
        msg = f"{self.last_result} | Placar: SUMO1 [{self.score1}] x [{self.score2}] SUMO2"
        self.pub_status.publish(String(msg))

    def ring_cb(self, msg: String):
        if msg.data in RINGS and msg.data != self.active_ring:
            self.active_ring = msg.data
            self.round_live = False
            self.last_result = "AGUARDANDO LARGADA"
            self.publish_status()

    def mode_cb(self, msg: String):
        m = msg.data.strip().lower()
        if m in ("duelo", "caixa") and m != self.mode:
            self.mode = m
            self.round_live = False
            self.last_result = "AGUARDANDO LARGADA"
            self.publish_status()

    def cmd_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd in ("start", "resume"):
            self.round_live = True
            self.last_result = "EM LUTA!"
            self.publish_status()
        elif cmd in ("pause", "stop"):
            self.round_live = False
            self.last_result = "PAUSADO"
            self.publish_status()
        elif cmd == "reset":
            self.round_live = False
            self.last_result = "PRONTO P/ LARGADA"
            self.publish_status()
        elif cmd == "zero_score":
            self.score1 = 0
            self.score2 = 0
            self.publish_status()
        elif cmd == "finish":
            self.round_live = False

    def models_cb(self, msg: ModelStates):
        self.poses = {
            name: (msg.pose[i].position.x, msg.pose[i].position.y)
            for i, name in enumerate(msg.name)
        }
        self.check_rules()

    def check_rules(self):
        if not self.round_live or "sumo1" not in self.poses:
            return

        _name, cx, cy, r_ext, box_name = RINGS[self.active_ring]
        s1_x, s1_y = self.poses["sumo1"]
        r1 = math.hypot(s1_x - cx, s1_y - cy)
        s1_out = r1 > (r_ext + self.KO_MARGIN_ROBOT)

        if self.mode == "duelo" and "sumo2" in self.poses:
            s2_x, s2_y = self.poses["sumo2"]
            r2 = math.hypot(s2_x - cx, s2_y - cy)
            s2_out = r2 > (r_ext + self.KO_MARGIN_ROBOT)

            if s1_out or s2_out:
                self.round_live = False
                # Para imediatamente os DOIS robos!
                self.pub_cmd.publish(String("finish"))
                if s2_out and not s1_out:
                    self.score1 += 1
                    self.last_result = "FIM DE ROUND: SUMO1 VENCEU! (sumo2 saiu)"
                elif s1_out and not s2_out:
                    self.score2 += 1
                    self.last_result = "FIM DE ROUND: SUMO2 VENCEU! (sumo1 saiu)"
                else:
                    self.last_result = "FIM DE ROUND: EMPATE (saidas simultaneas)"
                self.publish_status()

        else:
            # Modo treino contra caixa de 500g
            box_out = False
            if box_name in self.poses:
                bx, by = self.poses[box_name]
                box_out = math.hypot(bx - cx, by - cy) > (r_ext + self.KO_MARGIN_BOX)

            if box_out or s1_out:
                self.round_live = False
                self.pub_cmd.publish(String("finish"))
                if box_out and not s1_out:
                    self.score1 += 1
                    self.last_result = f"FIM DE TREINO: {box_name} EXPULSA! (Robo parou)"
                else:
                    self.last_result = "FIM DE TREINO: sumo1 saiu do ringue!"
                self.publish_status()


if __name__ == "__main__":
    rospy.init_node("sumo_referee")
    SumoReferee()
    rospy.spin()
