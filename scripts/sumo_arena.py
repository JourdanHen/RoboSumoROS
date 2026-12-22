#!/usr/bin/env python3
import math
import select
import sys
import termios
import tty
import time
import rospy
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
from std_msgs.msg import Float64, String

RINGS = {
    "1": ("Ringue 1 (Ø 77 cm - Oficial Mini-Sumo)", 0.00,  0.00, 0.385, 0.14, "alvo_dojo_1",  0.12,  0.16),
    "2": ("Ringue 2 (Ø 55 cm - Compacto)",          0.00,  2.20, 0.275, 0.10, "alvo_dojo_2",  0.09,  2.15),
    "3": ("Ringue 3 (Ø 105 cm - Intermediario)",    0.00, -2.30, 0.525, 0.18, "alvo_dojo_3", -0.15, -2.62),
    "4": ("Ringue 4 (Ø 154 cm - Pista Grande)",     2.60,  0.00, 0.770, 0.26, "alvo_dojo_4",  2.12,  0.35),
}

STRATEGIES = ["padrao", "tornado", "arco_flanco", "matador", "woodpecker", "emboscada"]

MENU = """
========================================================================
   PAINEL DE COMANDO DA ARENA — CONTROLE SIMULTANEO & ESTRATEGIAS
========================================================================
Comandos de Luta (acionam sumo1 e sumo2 AO MESMO TEMPO):
  s : LARGADA IMEDIATA (liga os dois robos no mesmo instante!)
  c : Contagem oficial de 5 segundos -> LARGADA SIMULTANEA
  p : PAUSAR / PARAR ambos os robos imediatamente
  r : RESETAR round no ringue atual (reposiciona robos + ergue bandeiras)

Estrategias de Combate (padrao | tornado | arco_flanco | matador | woodpecker | emboscada):
  e : Trocar estrategia do SUMO1 (cicla entre as 6 estrategias)
  t : Trocar estrategia do SUMO2 (cicla entre as 6 estrategias)

Troca de Ringue (no mapa arena_treinos.world):
  1 : Ringue 1 (Ø 77 cm)   |  2 : Ringue 2 (Ø 55 cm)
  3 : Ringue 3 (Ø 105 cm)  |  4 : Ringue 4 (Ø 154 cm - Pista Grande)

Bandeiras Manuais (com robos pausados):
  b : Abre / Fecha bandeiras do sumo1  |  n : Abre / Fecha bandeiras do sumo2
  q : Pausa os robos e fecha este painel
========================================================================
"""


class SumoArenaPanel:
    def __init__(self):
        self.current_ring = str(rospy.get_param("~initial_ring", "4"))
        if self.current_ring not in RINGS:
            self.current_ring = "1"

        self.models_present = set()
        self.flag1_down = False
        self.flag2_down = False
        self.strat1 = "padrao"
        self.strat2 = "padrao"

        self.pub_cmd = rospy.Publisher("/sumo_arena/command", String, queue_size=10)
        self.pub_ring = rospy.Publisher(
            "/sumo_arena/active_ring", String, queue_size=5, latch=True
        )
        self.pub_s1 = rospy.Publisher("/sumo1/set_strategy", String, queue_size=5)
        self.pub_s2 = rospy.Publisher("/sumo2/set_strategy", String, queue_size=5)
        self.pub_f1 = rospy.Publisher("/sumo1/flags/both", Float64, queue_size=5)
        self.pub_f2 = rospy.Publisher("/sumo2/flags/both", Float64, queue_size=5)

        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)
        rospy.Subscriber("/sumo1/active_strategy", String, self.s1_cb, queue_size=1)
        rospy.Subscriber("/sumo2/active_strategy", String, self.s2_cb, queue_size=1)
        self.set_model_srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

        rospy.sleep(0.3)
        self.pub_ring.publish(String(self.current_ring))

    def s1_cb(self, msg: String):
        self.strat1 = msg.data

    def s2_cb(self, msg: String):
        self.strat2 = msg.data

    def models_cb(self, msg: ModelStates):
        self.models_present = set(msg.name)

    def move_model(self, name: str, x: float, y: float, z: float, yaw: float = 0.0):
        if self.models_present and name not in self.models_present:
            return
        st = ModelState()
        st.model_name = name
        st.pose.position.x = x
        st.pose.position.y = y
        st.pose.position.z = z
        st.pose.orientation.z = math.sin(yaw / 2.0)
        st.pose.orientation.w = math.cos(yaw / 2.0)
        try:
            self.set_model_srv(st)
        except rospy.ServiceException as exc:
            print(f"[AVISO] Falha ao mover {name}: {exc}")

    def cycle_strategy(self, bot: int):
        if bot == 1:
            idx = (STRATEGIES.index(self.strat1) + 1) % len(STRATEGIES) if self.strat1 in STRATEGIES else 0
            new_s = STRATEGIES[idx]
            self.pub_s1.publish(String(new_s))
            print(f">> Estrategia SUMO1 -> {new_s.upper()}  (Duelo atual: {new_s.upper()} vs {self.strat2.upper()})")
        else:
            idx = (STRATEGIES.index(self.strat2) + 1) % len(STRATEGIES) if self.strat2 in STRATEGIES else 0
            new_s = STRATEGIES[idx]
            self.pub_s2.publish(String(new_s))
            print(f">> Estrategia SUMO2 -> {new_s.upper()}  (Duelo atual: {self.strat1.upper()} vs {new_s.upper()})")

    def setup_ring(self, ring_id: str):
        if ring_id not in RINGS:
            return
        self.current_ring = ring_id
        label, cx, cy, _rext, offset, box_name, bx, by = RINGS[ring_id]

        self.pub_cmd.publish(String("reset"))
        self.pub_ring.publish(String(ring_id))
        rospy.sleep(0.08)

        if "sumo2" in self.models_present:
            self.move_model(box_name, -8.0, float(ring_id) * 0.5, 0.05, 0.0)
            self.move_model("sumo1", cx - offset, cy, 0.004, 0.0)
            self.move_model("sumo2", cx + offset, cy, 0.004, math.pi)
            print(
                f">> [DUELO] {label} | sumo1 ({self.strat1.upper()}) vs sumo2 ({self.strat2.upper()}) PRONTOS. Aperte 's'!"
            )
        else:
            self.move_model("sumo1", cx - offset, cy, 0.004, 0.0)
            self.move_model(box_name, bx, by, 0.052, 0.0)
            print(f">> [TREINO] {label} | sumo1 ({self.strat1.upper()}) + {box_name} PRONTOS. Aperte 's'!")


def main():
    rospy.init_node("sumo_arena_panel")
    panel = SumoArenaPanel()

    if not sys.stdin.isatty():
        rospy.logerr("sumo_arena.py requer um terminal interativo.")
        return

    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print(MENU)
    print(
        f"Ringue: {RINGS[panel.current_ring][0]} | SUMO1={panel.strat1.upper()} vs SUMO2={panel.strat2.upper()}"
    )

    rate = rospy.Rate(30)
    try:
        while not rospy.is_shutdown():
            if select.select([sys.stdin], [], [], 0.0)[0]:
                k = sys.stdin.read(1).lower()
                if k == "s":
                    panel.pub_cmd.publish(String("start"))
                    print(
                        f">> LARGADA! SUMO1 ({panel.strat1.upper()}) vs SUMO2 ({panel.strat2.upper()})"
                    )
                elif k == "c":
                    panel.pub_cmd.publish(String("pause"))
                    print(">> Contagem regressiva CoRA (5s)...")
                    for sec in range(5, 0, -1):
                        print(f"   {sec}...")
                        time.sleep(1.0)
                    panel.pub_cmd.publish(String("start"))
                    print(
                        f">> LUTEM! SUMO1 ({panel.strat1.upper()}) vs SUMO2 ({panel.strat2.upper()})"
                    )
                elif k == "p":
                    panel.pub_cmd.publish(String("pause"))
                    print(">> PAUSADO: robos parados.")
                elif k == "r":
                    panel.setup_ring(panel.current_ring)
                elif k == "e":
                    panel.cycle_strategy(1)
                elif k == "t":
                    panel.cycle_strategy(2)
                elif k in ("1", "2", "3", "4"):
                    panel.setup_ring(k)
                elif k == "b":
                    panel.flag1_down = not panel.flag1_down
                    panel.pub_f1.publish(Float64(math.pi / 2.0 if panel.flag1_down else 0.0))
                    print(f">> Bandeiras sumo1: {'ABERTAS (90°)' if panel.flag1_down else 'LEVANTADAS (0°)'}")
                elif k == "n":
                    panel.flag2_down = not panel.flag2_down
                    panel.pub_f2.publish(Float64(math.pi / 2.0 if panel.flag2_down else 0.0))
                    print(f">> Bandeiras sumo2: {'ABERTAS (90°)' if panel.flag2_down else 'LEVANTADAS (0°)'}")
                elif k in ("q", "\x03"):
                    panel.pub_cmd.publish(String("pause"))
                    print(">> Encerrando painel (robos pausados).")
                    break
            rate.sleep()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
