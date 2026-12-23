#!/usr/bin/env python3
import math
import random
import select
import sys
import termios
import tty
import time
import rospy
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
from std_msgs.msg import String

RING_CX = 2.60
RING_CY = 0.00
RING_R_EXT = 0.770
KO_LIMIT = RING_R_EXT + 0.035
SPAWN_R = 0.460

# (namespace, nome_estrategia, cor_bandeira)
ROSTER = [
    ("sumo_padrao",     "PADRAO",      "BRANCO  "),
    ("sumo_matador",    "MATADOR",     "VERMELHO"),
    ("sumo_tornado",    "TORNADO",     "AMARELO "),
    ("sumo_arco",       "ARCO_FLANCO", "VERDE   "),
    ("sumo_woodpecker", "WOODPECKER",  "AZUL    "),
    ("sumo_emboscada",  "EMBOSCADA",   "CINZA   "),
]


class BattleRoyale6Panel:
    """
    Painel + Arbitro exclusivo da Batalha de 6 Robos (Pista Grande Ø 154 cm).
    - Nao interfere no fluxo de 2 robos (sumo_arena.py).
    - Para individualmente cada robo eliminado assim que sai do ringue.
    - Quando restar apenas 1 sobrevivente, para o campeao e contabiliza vitoria!
    """

    def __init__(self):
        self.round_live = False
        self.paused_mid = False
        self.status_banner = "AGUARDANDO LARGADA DOS 6 ROBOS"
        self.poses = {}
        self.eliminated = {}  # ns -> ordem de eliminacao (1 = primeiro a sair)
        self.wins = {ns: 0 for ns, _, _ in ROSTER}
        self.states = {ns: "PARADO" for ns, _, _ in ROSTER}
        self.order = list(range(len(ROSTER)))
        self.dirty = True

        self.pub_all = rospy.Publisher("/sumo_arena/command", String, queue_size=10)
        self.pub_bot = {
            ns: rospy.Publisher(f"/{ns}/ctrl_cmd", String, queue_size=5)
            for ns, _, _ in ROSTER
        }

        for ns, _, _ in ROSTER:
            rospy.Subscriber(
                f"/{ns}/controller_state",
                String,
                self.make_state_cb(ns),
                queue_size=1,
            )
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)
        self.set_model_srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

    def make_state_cb(self, ns: str):
        def _cb(msg: String):
            if self.states.get(ns) != msg.data:
                self.states[ns] = msg.data
                self.dirty = True
        return _cb

    def models_cb(self, msg: ModelStates):
        self.poses = {
            name: (msg.pose[i].position.x, msg.pose[i].position.y)
            for i, name in enumerate(msg.name)
        }
        self.check_eliminations()

    def check_eliminations(self):
        if not self.round_live:
            return

        changed = False
        for ns, strat, cor in ROSTER:
            if ns in self.eliminated or ns not in self.poses:
                continue
            x, y = self.poses[ns]
            if math.hypot(x - RING_CX, y - RING_CY) > KO_LIMIT:
                rank = len(self.eliminated) + 1
                self.eliminated[ns] = rank
                # Para imediatamente APENAS o robo eliminado!
                self.pub_bot[ns].publish(String("finish"))
                self.status_banner = f"ELIMINADO #{rank}: {strat} ({cor.strip()}) saiu do ringue!"
                changed = True

        alive = [item for item in ROSTER if item[0] not in self.eliminated and item[0] in self.poses]
        if len(alive) <= 1 and len(self.poses) > 0:
            self.round_live = False
            self.paused_mid = False
            self.pub_all.publish(String("finish"))
            if len(alive) == 1:
                w_ns, w_strat, w_cor = alive[0]
                self.wins[w_ns] += 1
                self.status_banner = f"CAMPEAO DO ROUND: {w_strat} (Bandeira {w_cor.strip()})! Todos parados."
            else:
                self.status_banner = "EMPATE FINAL (saidas simultaneas)! Todos parados."
            changed = True

        if changed:
            self.dirty = True

    def reset_arena(self, random_positions: bool = True):
        self.round_live = False
        self.paused_mid = False
        self.eliminated.clear()
        self.pub_all.publish(String("reset"))
        rospy.sleep(0.08)

        # Garante caixa fora da pista grande
        self.move_model("alvo_dojo_4", -8.0, 0.0, 0.05, 0.0)

        if random_positions:
            # Posiciona os 6 robos aleatoriamente por todo o ringue grande (distancia minima 0.24m)
            r_safe = RING_R_EXT - 0.14
            placed = []
            for ns, _, _ in ROSTER:
                chosen = (RING_CX, RING_CY)
                for _ in range(200):
                    r = r_safe * math.sqrt(random.random())
                    ang = random.uniform(0.0, 2.0 * math.pi)
                    x = RING_CX + r * math.cos(ang)
                    y = RING_CY + r * math.sin(ang)
                    if all(math.hypot(x - px, y - py) >= 0.24 for px, py in placed):
                        chosen = (x, y)
                        break
                placed.append(chosen)
                yaw = random.uniform(-math.pi, math.pi)
                self.move_model(ns, chosen[0], chosen[1], 0.005, yaw)
            self.status_banner = "6 ROBOS EM POSICOES ALEATORIAS NO RINGUE! Aperte 's' para largar."
        else:
            for slot_idx, roster_idx in enumerate(self.order):
                ns, _, _ = ROSTER[roster_idx]
                ang = slot_idx * (math.pi / 3.0)
                x = RING_CX + SPAWN_R * math.cos(ang)
                y = RING_CY + SPAWN_R * math.sin(ang)
                yaw = math.atan2(RING_CY - y, RING_CX - x)
                self.move_model(ns, x, y, 0.005, yaw)
            self.status_banner = "6 ROBOS NO HEXAGONO SIMETRICO (bandeiras erguidas). Aperte 's'!"
        self.dirty = True

    def move_model(self, name: str, x: float, y: float, z: float, yaw: float):
        st = ModelState()
        st.model_name = name
        st.pose.position.x = x
        st.pose.position.y = y
        st.pose.position.z = z
        st.pose.orientation.z = math.sin(yaw / 2.0)
        st.pose.orientation.w = math.cos(yaw / 2.0)
        try:
            self.set_model_srv(st)
        except rospy.ServiceException:
            pass

    def render(self):
        alive_cnt = sum(1 for ns, _, _ in ROSTER if ns not in self.eliminated)
        lines = [
            "\033[2J\033[H============================================================================",
            f"     BATALHA DE 6 ROBOS (TODOS CONTRA TODOS) — PISTA GRANDE Ø 154 cm",
            "============================================================================",
            f" Status : {self.status_banner}",
            f" Vivos  : {alive_cnt} / 6",
            "----------------------------------------------------------------------------",
            "  BANDEIRA  | ESTRATEGIA   | ESTADO           | DIST  | SITUACAO    | VITORIAS",
            "----------------------------------------------------------------------------",
        ]
        for ns, strat, cor in ROSTER:
            st = self.states.get(ns, "---")
            if ns in self.poses:
                x, y = self.poses[ns]
                r_str = f"{math.hypot(x - RING_CX, y - RING_CY):.2f}m"
            else:
                r_str = "  ---"
            if ns in self.eliminated:
                sit = f"FORA (#{self.eliminated[ns]})  "
            elif not self.round_live and alive_cnt == 1:
                sit = "CAMPEAO!   "
            elif self.round_live:
                sit = "EM COMBATE "
            else:
                sit = "PRONTO     "
            lines.append(
                f"  {cor}  | {strat:12s} | {st:16s} | {r_str:5s} | {sit} |   {self.wins[ns]}"
            )

        start_lbl = "Retomar batalha" if self.paused_mid else "LARGADA SIMULTANEA DOS 6!"
        lines.extend([
            "============================================================================",
            f"  s : {start_lbl:34s} p : Pausar todos os 6",
            "  c : Contagem 5s -> Largada oficial     r : Resetar em posicoes ALEATORIAS",
            "  h : Resetar em hexagono simetrico      z : Zerar ranking de vitorias",
            "  q : Pausar todos e sair",
            "============================================================================",
        ])
        sys.stdout.write("\n".join(lines) + "\n")
        sys.stdout.flush()
        self.dirty = False


def main():
    rospy.init_node("sumo_batalha6_panel")
    panel = BattleRoyale6Panel()

    if not sys.stdin.isatty():
        rospy.logerr("sumo_batalha6.py requer um terminal interativo.")
        return

    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    last_draw = time.time()

    rate = rospy.Rate(25)
    try:
        while not rospy.is_shutdown():
            now_wall = time.time()
            if panel.dirty or (now_wall - last_draw) > 0.25:
                panel.render()
                last_draw = now_wall

            if select.select([sys.stdin], [], [], 0.0)[0]:
                k = sys.stdin.read(1).lower()
                if k == "s":
                    if len(panel.eliminated) >= 5:
                        panel.reset_arena(random_positions=True)
                    cmd = "resume" if panel.paused_mid else "start"
                    panel.paused_mid = False
                    panel.round_live = True
                    panel.status_banner = "BATALHA EM ANDAMENTO! (6 estrategias no ringue)"
                    # So ativa os robos que ainda nao foram eliminados
                    for ns, _, _ in ROSTER:
                        if ns not in panel.eliminated:
                            panel.pub_bot[ns].publish(String(cmd))
                    panel.dirty = True
                elif k == "c":
                    panel.paused_mid = False
                    panel.round_live = False
                    panel.pub_all.publish(String("pause"))
                    for sec in range(5, 0, -1):
                        panel.status_banner = f"Contagem regressiva oficial CoRA: {sec}s..."
                        panel.render()
                        time.sleep(1.0)
                    panel.round_live = True
                    panel.status_banner = "LUTEM! 6 estrategias no ringue!"
                    for ns, _, _ in ROSTER:
                        if ns not in panel.eliminated:
                            panel.pub_bot[ns].publish(String("start"))
                    panel.dirty = True
                elif k == "p":
                    if panel.round_live:
                        panel.paused_mid = True
                    panel.round_live = False
                    panel.pub_all.publish(String("pause"))
                    panel.status_banner = "BATALHA PAUSADA (aperte 's' p/ retomar ou 'r' p/ resetar)"
                    panel.dirty = True
                elif k == "r":
                    panel.reset_arena(random_positions=True)
                elif k == "h":
                    panel.reset_arena(random_positions=False)
                elif k == "z":
                    panel.wins = {ns: 0 for ns, _, _ in ROSTER}
                    panel.status_banner = "Ranking de vitorias zerado!"
                    panel.dirty = True
                elif k in ("q", "\x03"):
                    panel.pub_all.publish(String("pause"))
                    break
            rate.sleep()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
