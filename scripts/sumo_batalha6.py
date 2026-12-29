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
SPAWN_R = 0.480

# (tecla, namespace, nome_estrategia, cor_bandeira)
ROSTER = [
    ("1", "sumo_padrao",     "PADRAO",      "BRANCO  "),
    ("2", "sumo_matador",    "MATADOR",     "VERMELHO"),
    ("3", "sumo_tornado",    "TORNADO",     "AMARELO "),
    ("4", "sumo_arco",       "ARCO_FLANCO", "VERDE   "),
    ("5", "sumo_woodpecker", "WOODPECKER",  "AZUL    "),
    ("6", "sumo_emboscada",  "EMBOSCADA",   "CINZA   "),
    ("7", "sumo_ia",         "IA (PPO)",    "CIANO   "),
    ("8", "sumo_xbox",       "XBOX MANUAL", "LARANJA "),
]


class BattleRoyalePanel:
    """
    Painel + Arbitro do Todos Contra Todos (2 a 7 robos, incluindo a IA PPO!).
    - Aperte [1..7] para ATIVAR [ON] ou DESATIVAR [OFF] qualquer robo no ringue.
    - Cada robo eliminado para individualmente; ultimo sobrevivente vence e trava.
    """

    def __init__(self):
        self.round_live = False
        self.paused_mid = False
        self.status_banner = "AGUARDANDO LARGADA (aperte 1..7 p/ ativar/tirar robos, 's' p/ largar)"
        self.poses = {}
        self.enabled = {ns: True for _, ns, _, _ in ROSTER}
        self.eliminated = {}  # ns -> ordem de eliminacao
        self.wins = {ns: 0 for _, ns, _, _ in ROSTER}
        self.states = {ns: "PARADO" for _, ns, _, _ in ROSTER}
        self.dirty = True

        self.pub_all = rospy.Publisher("/sumo_arena/command", String, queue_size=10)
        self.pub_bot = {
            ns: rospy.Publisher(f"/{ns}/ctrl_cmd", String, queue_size=5)
            for _, ns, _, _ in ROSTER
        }

        for _, ns, _, _ in ROSTER:
            rospy.Subscriber(
                f"/{ns}/controller_state", String, self.make_state_cb(ns), queue_size=1
            )
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/xbox_reset", String, self._xbox_reset_cb, queue_size=2)
        self.pending_xbox_reset = False
        self.set_model_srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

    def _xbox_reset_cb(self, _msg: String):
        self.pending_xbox_reset = True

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

    def active_roster(self):
        return [item for item in ROSTER if self.enabled[item[1]] and (not self.poses or item[1] in self.poses)]

    def check_eliminations(self):
        if not self.round_live:
            return

        changed = False
        active = self.active_roster()
        for _key, ns, strat, cor in active:
            if ns in self.eliminated or ns not in self.poses:
                continue
            x, y = self.poses[ns]
            if math.hypot(x - RING_CX, y - RING_CY) > KO_LIMIT:
                rank = len(self.eliminated) + 1
                self.eliminated[ns] = rank
                self.pub_bot[ns].publish(String("finish"))
                self.status_banner = f"ELIMINADO #{rank}: {strat} ({cor.strip()}) saiu do ringue!"
                changed = True

        alive = [item for item in active if item[1] not in self.eliminated]
        if len(alive) <= 1 and len(active) >= 2:
            self.round_live = False
            self.paused_mid = False
            self.pub_all.publish(String("finish"))
            if len(alive) == 1:
                _, w_ns, w_strat, w_cor = alive[0]
                self.wins[w_ns] += 1
                self.status_banner = f"CAMPEAO DO ROUND: {w_strat} (Bandeira {w_cor.strip()})! Todos parados."
            else:
                self.status_banner = "EMPATE FINAL (saidas simultaneas)! Todos parados."
            changed = True

        if changed:
            self.dirty = True

    def toggle_bot(self, key_char: str):
        target = None
        for item in ROSTER:
            if item[0] == key_char:
                target = item
                break
        if target is None:
            return

        _, ns, strat, _ = target
        currently_on = sum(1 for v in self.enabled.values() if v)
        if self.enabled[ns] and currently_on <= 2:
            self.status_banner = "Minimo de 2 robos ativos necessario para iniciar uma luta!"
            self.dirty = True
            return

        self.enabled[ns] = not self.enabled[ns]
        self.reset_arena(random_positions=True)
        estado = "ADICIONADO [ON]" if self.enabled[ns] else "RETIRADO [OFF]"
        total_on = sum(1 for v in self.enabled.values() if v)
        self.status_banner = f"{strat} {estado} -> Agora {total_on} robos prontos no ringue! Aperte 's'."
        self.dirty = True

    def reset_arena(self, random_positions: bool = True):
        self.round_live = False
        self.paused_mid = False
        self.eliminated.clear()
        self.pub_all.publish(String("reset"))
        rospy.sleep(0.08)

        # Garante caixa fora da pista grande
        self.move_model("alvo_dojo_4", -8.0, 0.0, 0.05, 0.0)

        # Estaciona robos desativados [OFF] organizados fora da arena
        off_idx = 0
        on_bots = []
        for _, ns, _, _ in ROSTER:
            if not self.enabled[ns]:
                self.move_model(ns, -7.0, -1.5 + off_idx * 0.45, 0.005, 0.0)
                off_idx += 1
            else:
                on_bots.append(ns)

        if random_positions:
            r_safe = RING_R_EXT - 0.14
            placed = []
            for ns in on_bots:
                chosen = (RING_CX, RING_CY)
                for _ in range(250):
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
            self.status_banner = f"{len(on_bots)} ROBOS EM POSICOES ALEATORIAS NO RINGUE! Aperte 's'."
        else:
            n = max(1, len(on_bots))
            for idx, ns in enumerate(on_bots):
                ang = idx * (2.0 * math.pi / n)
                x = RING_CX + SPAWN_R * math.cos(ang)
                y = RING_CY + SPAWN_R * math.sin(ang)
                yaw = math.atan2(RING_CY - y, RING_CX - x)
                self.move_model(ns, x, y, 0.005, yaw)
            self.status_banner = f"{len(on_bots)} ROBOS EM POLIGONO SIMETRICO! Aperte 's'."
        self.dirty = True

    def move_model(self, name: str, x: float, y: float, z: float, yaw: float):
        if self.poses and name not in self.poses:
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
        except rospy.ServiceException:
            pass

    def render(self):
        total_on = sum(1 for v in self.enabled.values() if v)
        alive_cnt = sum(1 for _, ns, _, _ in ROSTER if self.enabled[ns] and ns not in self.eliminated)
        lines = [
            "\033[2J\033[H================================================================================",
            f"     TODOS CONTRA TODOS (2 a 8 ROBOS: 6 CLASSICOS + IA + XBOX) — Ø 154 cm",
            "================================================================================",
            f" Status : {self.status_banner}",
            f" Ativos : {total_on} robos selecionados  |  Vivos no round: {alive_cnt} / {total_on}",
            "--------------------------------------------------------------------------------",
            "  TECLA | ON/OFF | BANDEIRA  | ESTRATEGIA   | ESTADO         | DIST  | SITUACAO    | VIT",
            "--------------------------------------------------------------------------------",
        ]
        for key_c, ns, strat, cor in ROSTER:
            is_on = self.enabled[ns]
            tag = " [ON] " if is_on else " [OFF]"
            st = self.states.get(ns, "---") if is_on else "FORA DA LUTA"
            if is_on and ns in self.poses:
                x, y = self.poses[ns]
                r_str = f"{math.hypot(x - RING_CX, y - RING_CY):.2f}m"
            else:
                r_str = "  ---"
            if not is_on:
                sit = "DESATIVADO "
            elif ns in self.eliminated:
                sit = f"FORA (#{self.eliminated[ns]})  "
            elif not self.round_live and alive_cnt == 1 and len(self.eliminated) > 0:
                sit = "CAMPEAO!   "
            elif self.round_live:
                sit = "EM COMBATE "
            else:
                sit = "PRONTO     "
            lines.append(
                f"   [{key_c}]  | {tag} | {cor}  | {strat:12s} | {st:14s} | {r_str:5s} | {sit} |  {self.wins[ns]}"
            )

        start_lbl = "Retomar batalha" if self.paused_mid else f"LARGADA SIMULTANEA ({total_on} robos!)"
        lines.extend([
            "================================================================================",
            f"  s : {start_lbl:36s} p : Pausar todos",
            "  c : Contagem 5s -> Largada oficial       r : Resetar em posicoes ALEATORIAS",
            "  h : Resetar em poligono simetrico        z : Zerar ranking de vitorias",
            "  1..8 : Ativar [ON] / Retirar [OFF] cada robo (teste 2 a 8 robos!)",
            "  q : Pausar todos e sair",
            "================================================================================",
        ])
        sys.stdout.write("\n".join(lines) + "\n")
        sys.stdout.flush()
        self.dirty = False


def main():
    rospy.init_node("sumo_batalha6_panel")
    panel = BattleRoyalePanel()

    if not sys.stdin.isatty():
        rospy.logerr("sumo_batalha6.py requer um terminal interativo.")
        return

    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    last_draw = time.time()

    rate = rospy.Rate(25)
    try:
        while not rospy.is_shutdown():
            if panel.pending_xbox_reset:
                panel.pending_xbox_reset = False
                panel.reset_arena(random_positions=True)
            now_wall = time.time()
            if panel.dirty or (now_wall - last_draw) > 0.25:
                panel.render()
                last_draw = now_wall

            if select.select([sys.stdin], [], [], 0.0)[0]:
                k = sys.stdin.read(1).lower()
                if k in ("1", "2", "3", "4", "5", "6", "7", "8"):
                    panel.toggle_bot(k)
                elif k == "s":
                    total_on = sum(1 for v in panel.enabled.values() if v)
                    if len(panel.eliminated) >= max(1, total_on - 1):
                        panel.reset_arena(random_positions=True)
                    cmd = "resume" if panel.paused_mid else "start"
                    panel.paused_mid = False
                    panel.round_live = True
                    panel.status_banner = f"BATALHA EM ANDAMENTO! ({total_on} robos no ringue)"
                    for _, ns, _, _ in ROSTER:
                        if panel.enabled[ns] and ns not in panel.eliminated:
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
                    total_on = sum(1 for v in panel.enabled.values() if v)
                    panel.status_banner = f"LUTEM! {total_on} robos no ringue!"
                    for _, ns, _, _ in ROSTER:
                        if panel.enabled[ns] and ns not in panel.eliminated:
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
                    panel.wins = {ns: 0 for _, ns, _, _ in ROSTER}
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
