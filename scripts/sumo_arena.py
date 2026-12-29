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
from std_msgs.msg import Float64, String

RINGS = {
    "1": ("Ringue 1 — Oficial Mini-Sumo (Ø 77 cm)", 0.00,  0.00, 0.385, 0.14, "alvo_dojo_1",  0.12,  0.16),
    "2": ("Ringue 2 — Compacto (Ø 55 cm)",          0.00,  2.20, 0.275, 0.10, "alvo_dojo_2",  0.09,  2.15),
    "3": ("Ringue 3 — Intermediario (Ø 105 cm)",    0.00, -2.30, 0.525, 0.18, "alvo_dojo_3", -0.15, -2.62),
    "4": ("Ringue 4 — Pista Grande (Ø 154 cm)",     2.60,  0.00, 0.770, 0.26, "alvo_dojo_4",  2.12,  0.35),
}

STRATEGIES = [
    ("padrao",        "Busca reta lenta + giro 150° na borda + ataque frontal"),
    ("tornado",       "Radar 360° no centro c/ 2 bandeiras abertas + bote"),
    ("arco_flanco",   "Abertura curva p/ lateral c/ 1 bandeira interna de isca"),
    ("matador",       "Toureiro: capa lateral esquerda + esquiva de re + costas"),
    ("woodpecker",    "Pica-pau: saltos curtos + finta pulsando bandeiras"),
    ("emboscada",     "Recua na largada c/ 2 bandeiras p/ atrair e contra-atacar"),
    ("ml_ppo",        "IA Machine Learning (PPO treinado nos 4 ringues)"),
    ("controle_xbox", "Controle Manual Xbox (RT/LT + Analogico X + LB/RB/A/Y)"),
]


class SumoArenaPanel:
    def __init__(self):
        self.current_ring = str(rospy.get_param("~initial_ring", "4"))
        if self.current_ring not in RINGS:
            self.current_ring = "1"

        self.models_present = set()
        self.mode = "duelo"
        self.match_status = "AGUARDANDO LARGADA | Placar: SUMO1 [0] x [0] SUMO2"
        self.is_paused_mid_round = False
        self.selecting_for_bot = None  # None, 1 (sumo1) ou 2 (sumo2)

        self.flag1_down = False
        self.flag2_down = False
        self.strat1 = "matador"
        self.strat2 = "padrao"
        self.dirty = True

        self.pub_cmd = rospy.Publisher("/sumo_arena/command", String, queue_size=10)
        self.pub_ring = rospy.Publisher(
            "/sumo_arena/active_ring", String, queue_size=5, latch=True
        )
        self.pub_mode = rospy.Publisher(
            "/sumo_arena/mode", String, queue_size=5, latch=True
        )
        self.pub_s1 = rospy.Publisher("/sumo1/set_strategy", String, queue_size=5)
        self.pub_s2 = rospy.Publisher("/sumo2/set_strategy", String, queue_size=5)
        self.pub_f1 = rospy.Publisher("/sumo1/flags/both", Float64, queue_size=5)
        self.pub_f2 = rospy.Publisher("/sumo2/flags/both", Float64, queue_size=5)

        rospy.Subscriber("/gazebo/model_states", ModelStates, self.models_cb, queue_size=1)
        rospy.Subscriber("/sumo1/active_strategy", String, self.s1_cb, queue_size=1)
        rospy.Subscriber("/sumo2/active_strategy", String, self.s2_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/active_ring", String, self.ring_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/mode", String, self.mode_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/match_status", String, self.status_cb, queue_size=5)
        rospy.Subscriber("/sumo_arena/xbox_reset", String, self._xbox_reset_cb, queue_size=2)
        self.pending_xbox_reset = False

    def _xbox_reset_cb(self, _msg: String):
        self.pending_xbox_reset = True

        self.set_model_srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        rospy.sleep(0.35)
        if self.models_present and "sumo2" not in self.models_present:
            self.mode = "caixa"
            self.pub_mode.publish(String("caixa"))

    def s1_cb(self, msg: String):
        if msg.data != self.strat1:
            self.strat1 = msg.data
            self.dirty = True

    def s2_cb(self, msg: String):
        if msg.data != self.strat2:
            self.strat2 = msg.data
            self.dirty = True

    def ring_cb(self, msg: String):
        if msg.data in RINGS and msg.data != self.current_ring:
            self.current_ring = msg.data
            self.dirty = True

    def mode_cb(self, msg: String):
        m = msg.data.strip().lower()
        if m in ("duelo", "caixa") and m != self.mode:
            self.mode = m
            self.dirty = True

    def status_cb(self, msg: String):
        if msg.data != self.match_status:
            self.match_status = msg.data
            if "FIM DE" in msg.data:
                self.is_paused_mid_round = False
            self.dirty = True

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
        except rospy.ServiceException:
            pass

    def sample_disk_point(self, cx: float, cy: float, r_max: float, half: str = "any"):
        """Sorteia (x, y) uniforme dentro do circulo (ou na metade 'left'/'right')."""
        for _ in range(100):
            r = r_max * math.sqrt(random.random())
            ang = random.uniform(0.0, 2.0 * math.pi)
            x = cx + r * math.cos(ang)
            y = cy + r * math.sin(ang)
            if half == "left" and x > cx - 0.065:
                continue
            if half == "right" and x < cx + 0.065:
                continue
            return x, y
        return cx + (-0.12 if half == "left" else 0.12), cy

    def setup_ring(self, ring_id: str):
        if ring_id not in RINGS:
            return
        self.current_ring = ring_id
        self.is_paused_mid_round = False
        _label, cx, cy, r_ext, _offset, box_name, _bx, _by = RINGS[ring_id]
        r_safe = max(0.10, r_ext - 0.115)  # Mantem margem segura da faixa branca (2.5cm + chassi)

        self.pub_cmd.publish(String("reset"))
        self.pub_ring.publish(String(ring_id))
        rospy.sleep(0.08)

        if self.mode == "duelo" and "sumo2" in self.models_present:
            self.move_model(box_name, -8.0, float(ring_id) * 0.5, 0.05, 0.0)
            # Cada robo nasce em posicao aleatoria dentro da sua propria metade do ringue
            x1, y1 = self.sample_disk_point(cx, cy, r_safe, half="left")
            x2, y2 = self.sample_disk_point(cx, cy, r_safe, half="right")
            yaw1 = random.uniform(-math.pi / 2.0, math.pi / 2.0)
            yaw2 = math.pi + random.uniform(-math.pi / 2.0, math.pi / 2.0)
            self.move_model("sumo1", x1, y1, 0.004, yaw1)
            self.move_model("sumo2", x2, y2, 0.004, yaw2)
        else:
            if "sumo2" in self.models_present:
                self.move_model("sumo2", -9.0, -2.0, 0.004, 0.0)
            # Robo e caixa de 500g em posicoes aleatorias no ringue (sem sobreposicao)
            x1, y1 = self.sample_disk_point(cx, cy, r_safe, half="any")
            bx, by = x1, y1
            for _ in range(100):
                tx, ty = self.sample_disk_point(cx, cy, r_safe, half="any")
                if math.hypot(tx - x1, ty - y1) >= 0.18:
                    bx, by = tx, ty
                    break
            yaw1 = random.uniform(-math.pi, math.pi)
            self.move_model("sumo1", x1, y1, 0.004, yaw1)
            self.move_model(box_name, bx, by, 0.052, random.uniform(0.0, math.pi))
        self.dirty = True

    def toggle_mode(self):
        if "sumo2" not in self.models_present:
            self.mode = "caixa"
        else:
            self.mode = "caixa" if self.mode == "duelo" else "duelo"
        self.pub_mode.publish(String(self.mode))
        self.setup_ring(self.current_ring)

    def strat_desc(self, code: str) -> str:
        for k, d in STRATEGIES:
            if k == code:
                return d
        return ""

    def render(self, notice: str = ""):
        ring_label = RINGS[self.current_ring][0]
        mode_label = (
            "DUELO 2 ROBOS (sumo1 vs sumo2)"
            if (self.mode == "duelo" and "sumo2" in self.models_present)
            else "TREINO 1 ROBO vs CAIXA 500g"
        )
        lines = [
            "\033[2J\033[H========================================================================",
            "           CENTRAL DE CONTROLE DA ARENA — ROBO SUMO ROS",
            "========================================================================",
            f" Status : {self.match_status}",
            f" Modo   : {mode_label}",
            f" Pista  : [{self.current_ring}] {ring_label}",
            "------------------------------------------------------------------------",
            f" SUMO1  : {self.strat1.upper():12s} ({self.strat_desc(self.strat1)})",
        ]
        if self.mode == "duelo" and "sumo2" in self.models_present:
            lines.append(
                f" SUMO2  : {self.strat2.upper():12s} ({self.strat_desc(self.strat2)})"
            )
        lines.append("========================================================================")

        if self.selecting_for_bot is not None:
            bot_lbl = f"SUMO{self.selecting_for_bot}"
            cur = self.strat1 if self.selecting_for_bot == 1 else self.strat2
            lines.append(f" >>> SELECIONE A ESTRATEGIA DO {bot_lbl} (atual: {cur.upper()}) — Luta PAUSADA:")
            for idx, (code, desc) in enumerate(STRATEGIES, start=1):
                mark = "*" if code == cur else " "
                lines.append(f"   [{idx}] {mark} {code:12s} - {desc}")
            lines.append("")
            lines.append("   Aperte [1..8] para confirmar ou [0 / ESC] para voltar ao menu.")
            lines.append("========================================================================")
        else:
            start_lbl = "Retomar luta de onde parou" if self.is_paused_mid_round else "Largada imediata (liga juntos!)"
            lines.extend([
                " [ LUTA & ROUND ]",
                f"   s : {start_lbl:36s} p : Pausar luta",
                "   c : Contagem 5s -> Largada oficial       r : Resetar posicoes no ringue",
                "   z : Zerar placar                         m : Alternar (2 Robos <-> Caixa 500g)",
                "",
                " [ ESCOLHER ESTRATEGIA (pausa automatico e abre menu 1..8 incl. IA e Xbox) ]",
                "   e : Escolher estrategia do SUMO1         t : Escolher estrategia do SUMO2",
                "",
                " [ MUDAR DE PISTA / RINGUE (reposiciona automatico) ]",
                "   1 : Ringue 1 (Ø 77 cm - Oficial)         2 : Ringue 2 (Ø 55 cm - Compacto)",
                "   3 : Ringue 3 (Ø 105 cm - Medio)          4 : Ringue 4 (Ø 154 cm - Pista Grande)",
                "",
                " [ BANDEIRAS MANUAIS & SAIDA ]",
                "   b : Bandeiras SUMO1 (90°/0°)   n : Bandeiras SUMO2 (90°/0°)   q : Sair",
                "========================================================================",
            ])

        if notice:
            lines.append(f" >> {notice}")
        sys.stdout.write("\n".join(lines) + "\n")
        sys.stdout.flush()
        self.dirty = False


def main():
    rospy.init_node("sumo_arena_panel")
    panel = SumoArenaPanel()

    if not sys.stdin.isatty():
        rospy.logerr("sumo_arena.py requer um terminal interativo.")
        return

    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    notice = ""

    rate = rospy.Rate(30)
    try:
        while not rospy.is_shutdown():
            if panel.pending_xbox_reset:
                panel.pending_xbox_reset = False
                panel.setup_ring(panel.current_ring)
                notice = "Round resetado pelo botao BACK do controle Xbox! Aperte START ou 's'."
            if panel.dirty:
                panel.render(notice)

            if select.select([sys.stdin], [], [], 0.0)[0]:
                raw = sys.stdin.read(1)
                k = raw.lower()

                # Sub-menu de selecao numerada de estrategia (1..8)
                if panel.selecting_for_bot is not None:
                    if k in ("1", "2", "3", "4", "5", "6", "7", "8"):
                        chosen = STRATEGIES[int(k) - 1][0]
                        bot_id = panel.selecting_for_bot
                        panel.selecting_for_bot = None
                        if bot_id == 1:
                            panel.strat1 = chosen
                            panel.pub_s1.publish(String(chosen))
                            notice = f"SUMO1 configurado para {chosen.upper()}! Aperte 's' (retomar) ou 'r' (resetar round)."
                        else:
                            panel.strat2 = chosen
                            panel.pub_s2.publish(String(chosen))
                            notice = f"SUMO2 configurado para {chosen.upper()}! Aperte 's' (retomar) ou 'r' (resetar round)."
                        panel.render(notice)
                    elif k in ("0", "\x1b", "e", "t", "p"):
                        panel.selecting_for_bot = None
                        notice = "Selecao cancelada."
                        panel.render(notice)
                    elif k in ("q", "\x03"):
                        panel.pub_cmd.publish(String("pause"))
                        break
                    continue

                # Menu Principal
                if k == "s":
                    cmd = "resume" if panel.is_paused_mid_round else "start"
                    panel.is_paused_mid_round = False
                    panel.pub_cmd.publish(String(cmd))
                    notice = "Luta ATIVA!"
                    panel.render(notice)
                elif k == "c":
                    panel.is_paused_mid_round = False
                    panel.pub_cmd.publish(String("pause"))
                    for sec in range(5, 0, -1):
                        panel.render(f"Contagem regressiva oficial CoRA: {sec}s...")
                        time.sleep(1.0)
                    panel.pub_cmd.publish(String("start"))
                    notice = "LUTEM! Largada simultanea disparada!"
                    panel.render(notice)
                elif k == "p":
                    if "EM LUTA" in panel.match_status:
                        panel.is_paused_mid_round = True
                    panel.pub_cmd.publish(String("pause"))
                    notice = "Luta PAUSADA. Pode trocar estrategia (e/t), retomar (s) ou resetar (r)."
                    panel.render(notice)
                elif k == "r":
                    panel.setup_ring(panel.current_ring)
                    notice = "Round resetado na linha de largada com bandeiras erguidas. Aperte 's'!"
                    panel.render(notice)
                elif k == "z":
                    panel.pub_cmd.publish(String("zero_score"))
                    notice = "Placar zerado (0 x 0)."
                    panel.render(notice)
                elif k == "m":
                    panel.toggle_mode()
                    notice = f"Modo alterado para: {'DUELO 2 ROBOS' if panel.mode == 'duelo' else 'TREINO CAIXA 500g'}."
                    panel.render(notice)
                elif k == "e":
                    if "EM LUTA" in panel.match_status:
                        panel.is_paused_mid_round = True
                    panel.pub_cmd.publish(String("pause"))
                    panel.selecting_for_bot = 1
                    notice = "Escolha [1..8] para definir a estrategia do SUMO1."
                    panel.render(notice)
                elif k == "t":
                    if "EM LUTA" in panel.match_status:
                        panel.is_paused_mid_round = True
                    panel.pub_cmd.publish(String("pause"))
                    panel.selecting_for_bot = 2
                    notice = "Escolha [1..8] para definir a estrategia do SUMO2."
                    panel.render(notice)
                elif k in ("1", "2", "3", "4"):
                    panel.setup_ring(k)
                    notice = f"Trocado para {RINGS[k][0]}. Aperte 's' para iniciar!"
                    panel.render(notice)
                elif k == "b":
                    panel.flag1_down = not panel.flag1_down
                    panel.pub_f1.publish(Float64(math.pi / 2.0 if panel.flag1_down else 0.0))
                    notice = f"Bandeiras SUMO1: {'ABERTAS (90°)' if panel.flag1_down else 'LEVANTADAS (0°)'}"
                    panel.render(notice)
                elif k == "n":
                    panel.flag2_down = not panel.flag2_down
                    panel.pub_f2.publish(Float64(math.pi / 2.0 if panel.flag2_down else 0.0))
                    notice = f"Bandeiras SUMO2: {'ABERTAS (90°)' if panel.flag2_down else 'LEVANTADAS (0°)'}"
                    panel.render(notice)
                elif k in ("q", "\x03"):
                    panel.pub_cmd.publish(String("pause"))
                    break
            rate.sleep()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
