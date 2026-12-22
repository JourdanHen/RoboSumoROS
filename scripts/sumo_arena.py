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

# Definicao dos 4 ringues em worlds/arena_treinos.world:
# id: (nome, cx, cy, r_ext, shikiri_offset, alvo_box_name, box_x, box_y)
RINGS = {
    "1": ("Ringue 1 (Ø 77 cm - Oficial Mini-Sumo)", 0.00,  0.00, 0.385, 0.14, "alvo_dojo_1",  0.12,  0.16),
    "2": ("Ringue 2 (Ø 55 cm - Compacto)",          0.00,  2.20, 0.275, 0.10, "alvo_dojo_2",  0.09,  2.15),
    "3": ("Ringue 3 (Ø 105 cm - Intermediario)",    0.00, -2.30, 0.525, 0.18, "alvo_dojo_3", -0.15, -2.62),
    "4": ("Ringue 4 (Ø 154 cm - Pista Grande)",     2.60,  0.00, 0.770, 0.26, "alvo_dojo_4",  2.12,  0.35),
}

MENU = """
========================================================================
   PAINEL DE COMANDO DA ARENA — CONTROLE SIMULTANEO (1 OU 2 ROBOS)
========================================================================
Comandos de Luta (acionam sumo1 e sumo2 AO MESMO TEMPO):
  s : LARGADA IMEDIATA (liga os dois robos no mesmo instante!)
  c : Contagem oficial de 5 segundos -> LARGADA SIMULTANEA
  p : PAUSAR / PARAR ambos os robos imediatamente
  r : RESETAR round no ringue atual (para e reposiciona os robos/caixa)

Troca de Ringue (no mapa arena_treinos.world):
  1 : Ir para Ringue 1 (Ø 77 cm  - Oficial Mini-Sumo)
  2 : Ir para Ringue 2 (Ø 55 cm  - Compacto)
  3 : Ir para Ringue 3 (Ø 105 cm - Intermediario)
  4 : Ir para Ringue 4 (Ø 154 cm - Pista Grande)

Bandeiras:
  b : Abre / Fecha bandeiras do sumo1 (90° <-> 0°)
  n : Abre / Fecha bandeiras do sumo2 (90° <-> 0°)

Outros:
  q : Pausa os robos e fecha este painel
========================================================================
(Para ver sensores, estados e placar ao vivo, abra outro terminal com:
 rosrun robo_sumo sumo_monitor.py)
"""


class SumoArenaPanel:
    def __init__(self):
        self.current_ring = str(rospy.get_param("~initial_ring", "4"))
        if self.current_ring not in RINGS:
            self.current_ring = "1"

        self.models_present = set()
        self.flag1_down = False
        self.flag2_down = False

        self.pub_cmd = rospy.Publisher("/sumo_arena/command", String, queue_size=10)
        self.pub_ring = rospy.Publisher(
            "/sumo_arena/active_ring", String, queue_size=5, latch=True
        )
        self.pub_f1 = rospy.Publisher("/sumo1/flags/both", Float64, queue_size=5)
        self.pub_f2 = rospy.Publisher("/sumo2/flags/both", Float64, queue_size=5)

        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)
        self.set_model_srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

        rospy.sleep(0.3)
        self.pub_ring.publish(String(self.current_ring))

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

    def setup_ring(self, ring_id: str):
        if ring_id not in RINGS:
            return
        self.current_ring = ring_id
        label, cx, cy, _rext, offset, box_name, bx, by = RINGS[ring_id]

        # 1) Pausa ambos os controladores imediatamente
        self.pub_cmd.publish(String("reset"))
        self.pub_ring.publish(String(ring_id))
        rospy.sleep(0.08)

        has_sumo2 = "sumo2" in self.models_present

        if has_sumo2:
            # Modo Duelo 2 Robos: tira a caixa do meio do ringue e alinha sumo1 vs sumo2 frente a frente
            self.move_model(box_name, -8.0, float(ring_id) * 0.5, 0.05, 0.0)
            self.move_model("sumo1", cx - offset, cy, 0.004, 0.0)
            self.move_model("sumo2", cx + offset, cy, 0.004, math.pi)
            print(f">> [DUELO 2 ROBOS] {label}: sumo1 vs sumo2 posicionados e PARADOS. Aperte 's' (ou 'c') para largar!")
        else:
            # Modo Treino 1 Robo vs Caixa de 500g
            self.move_model("sumo1", cx - offset, cy, 0.004, 0.0)
            self.move_model(box_name, bx, by, 0.052, 0.0)
            print(f">> [TREINO CAIXA 500g] {label}: sumo1 + {box_name} posicionados. Aperte 's' para iniciar!")


def main():
    rospy.init_node("sumo_arena_panel")
    panel = SumoArenaPanel()

    if not sys.stdin.isatty():
        rospy.logerr("sumo_arena.py requer um terminal interativo.")
        return

    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print(MENU)
    print(f"Ringue selecionado atual: {RINGS[panel.current_ring][0]}")

    rate = rospy.Rate(30)
    try:
        while not rospy.is_shutdown():
            if select.select([sys.stdin], [], [], 0.0)[0]:
                k = sys.stdin.read(1).lower()
                if k == "s":
                    panel.pub_cmd.publish(String("start"))
                    print(">> LARGADA! Robos ATIVADOS simultaneamente!")
                elif k == "c":
                    panel.pub_cmd.publish(String("pause"))
                    print(">> Contagem regressiva CoRA (5s)...")
                    for sec in range(5, 0, -1):
                        print(f"   {sec}...")
                        time.sleep(1.0)
                    panel.pub_cmd.publish(String("start"))
                    print(">> LUTEM! Robos ATIVADOS simultaneamente!")
                elif k == "p":
                    panel.pub_cmd.publish(String("pause"))
                    print(">> PAUSADO: robos parados.")
                elif k == "r":
                    panel.setup_ring(panel.current_ring)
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
