#!/usr/bin/env python3
import math
import os
import select
import sys
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Float64, Int32MultiArray, String

try:
    from stable_baselines3 import PPO
    HAS_SB3 = True
except Exception:
    HAS_SB3 = False

try:
    import termios
    import tty
    HAS_TTY = sys.stdin.isatty()
except Exception:
    HAS_TTY = False

STRATEGIES = [
    "padrao",         # 1: Busca reta lenta + giro 150 na borda + ataque frontal
    "tornado",        # 2: Giro radar no centro c/ 2 bandeiras abertas + bote
    "arco_flanco",    # 3: Abertura curva p/ flanco c/ bandeira interna de isca
    "matador",        # 4: Toureiro (isca com 1 bandeira + esquiva lateral + contra-ataque)
    "woodpecker",     # 5: Pica-pau (pulsos anda/para + finta de bandeiras)
    "emboscada",      # 6: Recuo tatico na largada + espera c/ bandeiras + contra-ataque
    "ml_ppo",         # 7: Controlador de Machine Learning (PPO treinado em RL)
    "controle_xbox",  # 8: Controle Manual via Controle Xbox (RT/LT + Analogico X + LB/RB/A/Y)
]

STANDALONE_HELP = """
====================================================================
   CONTROLADOR CONVENCIONAL MULTI-ESTRATEGIA
====================================================================
Teclas neste terminal:
  s : Liga / Pausa o robo
  e : Troca a estrategia deste robo (padrao/tornado/arco_flanco/matador/woodpecker/emboscada)
  b : Abre / Fecha manualmente as bandeiras (quando PARADO)
  q : Para o robo e encerra
====================================================================
"""


class SumoControllerV1:
    WHEEL_RADIUS = 0.016
    WHEEL_SEPARATION = 0.082
    TURN_150_RAD = math.radians(150.0)
    SLIP_COMPENSATION = 1.06
    HALF_PI = math.pi / 2.0

    def __init__(self):
        self.ns = rospy.get_param("~robot_ns", "sumo1").strip("/")
        auto_start = rospy.get_param("~auto_start", True)
        self.interactive_keys = rospy.get_param("~interactive_keys", True)
        init_strat = str(rospy.get_param("~strategy", "padrao")).strip().lower()
        self.strategy = init_strat if init_strat in STRATEGIES else "padrao"

        self.v_search = rospy.get_param("~v_search", 0.20)
        self.v_attack = rospy.get_param("~v_attack", 0.68)
        self.v_reverse = rospy.get_param("~v_reverse", -0.48)
        self.w_border = rospy.get_param("~w_border", 4.6)
        self.w_align_fast = rospy.get_param("~w_align_fast", 5.2)
        self.w_align_fine = rospy.get_param("~w_align_fine", 3.4)
        self.detect_range = rospy.get_param("~detect_range", 0.72)
        self.reverse_time = rospy.get_param("~reverse_time", 0.30)

        self.opp = [0.80] * 5
        self.border = [0] * 4
        self.wheel_pos = None
        self.flags_norm = [0.0, 0.0]
        self.ml_model = None
        self.ml_prev_vw = [0.0, 0.0]
        self.ml_last_time = rospy.Time(0)
        self.ml_last_twist = Twist()
        self.xbox_twist = Twist()
        self.xbox_flags = (0.0, 0.0)
        default_model = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "rl",
            "models",
            "ppo_sumo_latest.zip",
        )
        self.model_path = rospy.get_param("~model_path", default_model)
        if self.strategy == "ml_ppo":
            self._ensure_ml_loaded()

        self.active = bool(auto_start)
        self.arena_mode = "duelo"
        self.flag_targets = (0.0, 0.0)
        self.state = "BUSCA" if self.active else "PARADO"
        now = rospy.Time.now()
        self.state_start = now
        self.match_start = now
        self.opening_done = False
        self.last_dodge_time = rospy.Time(0)

        self.turn_dir = 1.0
        self.turn_accum = 0.0
        self.last_seen_dir = 0.0
        self.last_seen_time = rospy.Time(0)

        self.pub_vel = rospy.Publisher(f"/{self.ns}/cmd_vel", Twist, queue_size=5)
        self.pub_flag_l = rospy.Publisher(
            f"/{self.ns}/flags/left", Float64, queue_size=5, latch=True
        )
        self.pub_flag_r = rospy.Publisher(
            f"/{self.ns}/flags/right", Float64, queue_size=5, latch=True
        )
        self.pub_state = rospy.Publisher(
            f"/{self.ns}/controller_state", String, queue_size=5, latch=True
        )
        self.pub_strat = rospy.Publisher(
            f"/{self.ns}/active_strategy", String, queue_size=5, latch=True
        )

        self.pub_state.publish(String(self.state))
        self.pub_strat.publish(String(self.strategy))
        self.set_flags(0.0, 0.0, force=True)

        rospy.Subscriber(
            f"/{self.ns}/opponent_sensors", Float32MultiArray, self.opp_cb, queue_size=1
        )
        rospy.Subscriber(
            f"/{self.ns}/border_sensors", Int32MultiArray, self.border_cb, queue_size=1
        )
        rospy.Subscriber(
            f"/{self.ns}/joint_states", JointState, self.joint_cb, queue_size=1
        )
        rospy.Subscriber("/sumo_arena/command", String, self.arena_cmd_cb, queue_size=10)
        rospy.Subscriber(f"/{self.ns}/ctrl_cmd", String, self.arena_cmd_cb, queue_size=10)
        rospy.Subscriber("/sumo_arena/mode", String, self.mode_cb, queue_size=5)
        rospy.Subscriber(f"/{self.ns}/set_strategy", String, self.strategy_cb, queue_size=5)
        rospy.Subscriber("/xbox/cmd_vel", Twist, self.xbox_vel_cb, queue_size=5)
        rospy.Subscriber("/xbox/flags", Float32MultiArray, self.xbox_flags_cb, queue_size=5)

    def xbox_vel_cb(self, msg: Twist):
        self.xbox_twist = msg

    def xbox_flags_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 2:
            self.xbox_flags = (float(msg.data[0]), float(msg.data[1]))

    def mode_cb(self, msg: String):
        self.arena_mode = msg.data.strip().lower()
        if self.arena_mode == "caixa" and self.ns == "sumo2":
            self.set_active(False)

    def set_flags(self, left_rad: float, right_rad: float, force: bool = False):
        target = (round(float(left_rad), 4), round(float(right_rad), 4))
        if force or target != self.flag_targets:
            self.flag_targets = target
            self.pub_flag_l.publish(Float64(target[0]))
            self.pub_flag_r.publish(Float64(target[1]))

    def _ensure_ml_loaded(self) -> bool:
        if self.ml_model is not None:
            return True
        if not HAS_SB3 or not os.path.exists(self.model_path):
            rospy.logwarn("[%s] Modelo PPO indisponivel em %s", self.ns, self.model_path)
            return False
        self.ml_model = PPO.load(self.model_path, device="cpu")
        return True

    def set_strategy_name(self, name: str):
        clean = name.strip().lower()
        if clean == "next":
            idx = (STRATEGIES.index(self.strategy) + 1) % len(STRATEGIES)
            clean = STRATEGIES[idx]
        if clean in STRATEGIES:
            if clean == "ml_ppo":
                self._ensure_ml_loaded()
            self.strategy = clean
            self.pub_strat.publish(String(self.strategy))

    def strategy_cb(self, msg: String):
        self.set_strategy_name(msg.data)

    def opp_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 5:
            self.opp = list(msg.data[:5])

    def border_cb(self, msg: Int32MultiArray):
        if len(msg.data) >= 4:
            self.border = list(msg.data[:4])

    def joint_cb(self, msg: JointState):
        try:
            il_f = msg.name.index("joint_bandeira_esquerda")
            ir_f = msg.name.index("joint_bandeira_direita")
            self.flags_norm = [
                float(np.clip(msg.position[il_f] / self.HALF_PI, 0.0, 1.0)),
                float(np.clip(msg.position[ir_f] / self.HALF_PI, 0.0, 1.0)),
            ]
        except ValueError:
            pass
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

    def arena_cmd_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        # No modo treino com caixa, o sumo2 fica estacionado fora e desativado
        if self.arena_mode == "caixa" and self.ns == "sumo2" and cmd in ("start", "resume", "toggle"):
            self.set_active(False)
            return

        if cmd == "start":
            self.set_active(True, fresh_round=True)
        elif cmd == "resume":
            self.set_active(True, fresh_round=False)
        elif cmd in ("pause", "stop"):
            self.set_active(False)
        elif cmd == "finish":
            # Quando alguem perde o round, os DOIS robos param imediatamente!
            self.active = False
            self.last_seen_dir = 0.0
            self.turn_accum = 0.0
            self.pub_vel.publish(Twist())
            self.set_state("FIM_ROUND")
        elif cmd == "toggle":
            self.set_active(not self.active, fresh_round=not self.active)
        elif cmd == "reset":
            self.set_active(False)
            # Na largada regulamentar (10x10cm), bandeiras voltam levantadas p/ cima!
            self.set_flags(0.0, 0.0, force=True)

    def set_active(self, enable: bool, fresh_round: bool = True):
        self.active = enable
        self.last_seen_dir = 0.0
        self.turn_accum = 0.0
        now = rospy.Time.now()
        if not enable:
            self.pub_vel.publish(Twist())
            self.set_state("PARADO")
        else:
            if fresh_round:
                self.opening_done = False
                self.match_start = now
                self.last_dodge_time = rospy.Time(0)
                self.set_state("ABERTURA" if self.strategy in ("arco_flanco", "emboscada") else "BUSCA")
            else:
                # Retomando apos pausa no meio do round sem repetir abertura de largada
                self.opening_done = True
                self.set_state("BUSCA")

    def set_state(self, new_state: str):
        if self.state != new_state:
            self.state = new_state
            self.state_start = rospy.Time.now()
            if new_state == "BORDA_GIRO_150":
                self.turn_accum = 0.0
            self.pub_state.publish(String(self.state))

    def state_elapsed(self) -> float:
        return (rospy.Time.now() - self.state_start).to_sec()

    def step(self):
        if not self.active:
            self.ml_prev_vw = [0.0, 0.0]
            self.pub_vel.publish(Twist())
            return

        now = rospy.Time.now()

        # =====================================================================
        # MODO 8: CONTROLE MANUAL VIA CONTROLE XBOX
        # =====================================================================
        if self.strategy == "controle_xbox":
            self.set_state("MANUAL_XBOX")
            self.set_flags(self.xbox_flags[0], self.xbox_flags[1])
            self.pub_vel.publish(self.xbox_twist)
            return

        # =====================================================================
        # MODO 7: CONTROLADOR DE MACHINE LEARNING (PPO) a 20 Hz
        # =====================================================================
        if self.strategy == "ml_ppo" and self._ensure_ml_loaded():
            self.set_state("ML_PPO_ATIVO")
            if (now - self.ml_last_time).to_sec() >= 0.05 or self.ml_last_time == rospy.Time(0):
                opp_norm = [min(max(d / 0.80, 0.0), 1.0) for d in self.opp]
                brd = [float(b) for b in self.border]
                obs = np.array(opp_norm + brd + self.flags_norm + self.ml_prev_vw, dtype=np.float32)
                action, _ = self.ml_model.predict(obs, deterministic=True)
                act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
                t = Twist()
                t.linear.x = float(-0.50 + (act[0] + 1.0) * 0.5 * (0.72 - (-0.50)))
                t.angular.z = float(act[1] * 5.5)
                fl_rad = float((act[2] + 1.0) * 0.5 * self.HALF_PI)
                fr_rad = float((act[3] + 1.0) * 0.5 * self.HALF_PI)
                self.ml_last_twist = t
                self.ml_prev_vw = [float(act[0]), float(act[1])]
                self.ml_last_time = now
                self.set_flags(fl_rad, fr_rad)
            self.pub_vel.publish(self.ml_last_twist)
            return

        match_dt = (now - self.match_start).to_sec()
        fl_b, fr_b, rl_b, rr_b = self.border
        fl_d, fc_d, fr_d, sl_d, sr_d = self.opp
        twist = Twist()

        # =====================================================================
        # PRIORIDADE 1 (INEGOCIAVEL): Seguranca de Borda Branca
        # =====================================================================
        if (fl_b or fr_b) and self.state not in ("BORDA_RECUO", "BORDA_GIRO_150"):
            self.turn_dir = -1.0 if (fl_b and not fr_b) else 1.0
            self.last_seen_dir = 0.0
            self.opening_done = True
            self.set_state("BORDA_RECUO")

        if self.state == "BORDA_RECUO":
            dt_recuo = self.state_elapsed()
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
            if rl_b or rr_b:
                twist.linear.x = 0.15
            twist.angular.z = self.turn_dir * self.w_border
            if self.turn_accum >= target_rad or dt_giro >= max_turn_time:
                self.set_state("BUSCA")
            else:
                self.pub_vel.publish(twist)
                return

        # Se estiver recuando numa manobra tatica (matador/emboscada) e a traseira tocar a borda, aborta o recuo!
        if rl_b or rr_b:
            self.opening_done = True
            if self.state in ("MATADOR_ESQUIVA", "ABERTURA"):
                self.set_state("BUSCA")
            twist.linear.x = 0.32
            self.pub_vel.publish(twist)
            return

        # =====================================================================
        # MANOBRA EM EXECUCAO: Esquiva e Contra-Ataque do MATADOR (Toureiro)
        # =====================================================================
        if self.state == "MATADOR_ESQUIVA":
            # Mantem bandeira esquerda aberta (capa) enquanto tira o chassi em curva de re p/ direita
            self.set_flags(self.HALF_PI, 0.0)
            if self.state_elapsed() < 0.34:
                twist.linear.x = -0.40
                twist.angular.z = 4.6
                self.pub_vel.publish(twist)
                return
            self.set_state("MATADOR_GIRO")

        if self.state == "MATADOR_GIRO":
            # Recolhe a capa e gira forte p/ pegar o flanco/costas do rival que passou direto
            self.set_flags(0.0, 0.0)
            if fc_d < self.detect_range or self.state_elapsed() >= 0.32:
                self.set_state("ATACAR" if fc_d < self.detect_range else "BUSCA")
            else:
                twist.linear.x = 0.08
                twist.angular.z = 5.2
                self.pub_vel.publish(twist)
                return

        # =====================================================================
        # ROTINAS DE ABERTURA DE LARGADA (arco_flanco e emboscada)
        # =====================================================================
        if not self.opening_done:
            if self.strategy == "arco_flanco":
                # 0.00-0.18s: pivo rapido p/ direita (-45 deg); 0.18-0.95s: arco veloz c/ bandeira esquerda estendida pro centro
                if match_dt < 0.18:
                    self.set_state("ABERTURA_FLANCO")
                    self.set_flags(self.HALF_PI, 0.0)
                    twist.linear.x = 0.15
                    twist.angular.z = -4.6
                    self.pub_vel.publish(twist)
                    return
                elif match_dt < 0.95 and sl_d >= 0.45 and fc_d >= 0.30:
                    self.set_state("ABERTURA_ARCO")
                    self.set_flags(self.HALF_PI, 0.0)
                    twist.linear.x = 0.50
                    twist.angular.z = 2.4
                    self.pub_vel.publish(twist)
                    return
                else:
                    self.opening_done = True

            elif self.strategy == "emboscada":
                # 0.00-0.48s: recua devagar para atrair o rival; 0.48-1.35s: espera com as 2 bandeiras abertas
                if match_dt < 0.48:
                    self.set_state("EMBOSCADA_RECUO")
                    self.set_flags(self.HALF_PI, self.HALF_PI)
                    twist.linear.x = -0.28
                    self.pub_vel.publish(twist)
                    return
                elif match_dt < 1.35 and min(fl_d, fc_d, fr_d) >= 0.42:
                    self.set_state("EMBOSCADA_ESPERA")
                    self.set_flags(self.HALF_PI, self.HALF_PI)
                    self.pub_vel.publish(Twist())
                    return
                else:
                    self.opening_done = True

        # =====================================================================
        # PRIORIDADE 2: Deteccao de Oponente, Gatilhos Taticos e Ataque
        # =====================================================================
        see_fc = fc_d < self.detect_range
        see_fl = fl_d < self.detect_range
        see_fr = fr_d < self.detect_range
        see_sl = sl_d < self.detect_range
        see_sr = sr_d < self.detect_range

        # Gatilho especial MATADOR: oponente carregando de frente a curta distancia (< 0.34m)
        if (
            self.strategy == "matador"
            and (fc_d < 0.34 or fl_d < 0.34)
            and (now - self.last_dodge_time).to_sec() > 2.6
        ):
            self.last_dodge_time = now
            self.last_seen_dir = 0.0
            self.set_state("MATADOR_ESQUIVA")
            twist.linear.x = -0.40
            twist.angular.z = 4.6
            self.pub_vel.publish(twist)
            return

        if see_fc:
            # WoodPecker aproxima em pulsos ate chegar perto (< 0.42m), depois da o bote continuo!
            if self.strategy == "woodpecker" and fc_d > 0.42:
                cycle = match_dt % 0.38
                if cycle < 0.22:
                    self.set_state("FINTA_PULSO")
                    self.set_flags(self.HALF_PI, self.HALF_PI)
                    twist.linear.x = 0.38
                else:
                    self.set_state("FINTA_PAUSA")
                    self.set_flags(0.0, 0.0)
                    twist.linear.x = 0.0
                self.pub_vel.publish(twist)
                return

            # Alvo travado no sensor central -> recolhe bandeiras p/ impacto limpo e ATACA COM TUDO!
            self.set_state("ATACAR")
            self.set_flags(0.0, 0.0)
            self.last_seen_dir = 0.0
            twist.linear.x = self.v_attack
            if see_fl and not see_fr:
                twist.angular.z = 1.2
            elif see_fr and not see_fl:
                twist.angular.z = -1.2
            self.pub_vel.publish(twist)
            return

        if see_fl or see_fr or see_sl or see_sr:
            self.set_state("ALINHAR")
            left_min = min(fl_d if see_fl else 9.9, sl_d if see_sl else 9.9)
            right_min = min(fr_d if see_fr else 9.9, sr_d if see_sr else 9.9)
            self.last_seen_dir = 1.0 if left_min <= right_min else -1.0
            self.last_seen_time = now

            if (self.last_seen_dir > 0 and see_fl) or (self.last_seen_dir < 0 and see_fr):
                twist.linear.x = 0.12
                twist.angular.z = self.last_seen_dir * self.w_align_fine
            else:
                twist.linear.x = 0.0
                twist.angular.z = self.last_seen_dir * self.w_align_fast
            self.pub_vel.publish(twist)
            return

        if self.last_seen_dir != 0.0 and (now - self.last_seen_time).to_sec() < 0.45:
            self.set_state("ALINHAR")
            twist.angular.z = self.last_seen_dir * self.w_align_fast
            self.pub_vel.publish(twist)
            return
        self.last_seen_dir = 0.0

        # =====================================================================
        # PRIORIDADE 3: Busca Especifica de Cada Estrategia
        # =====================================================================
        if self.strategy == "tornado":
            # Radar 360 no centro do ringue com as 2 bandeiras estendidas (25cm de largura optica)
            self.set_state("BUSCA_TORNADO")
            self.set_flags(self.HALF_PI, self.HALF_PI)
            twist.linear.x = 0.05
            twist.angular.z = 3.8

        elif self.strategy == "arco_flanco":
            # Varredura curva contínua com bandeira interna estendida
            self.set_state("BUSCA_ARCO")
            self.set_flags(self.HALF_PI, 0.0)
            twist.linear.x = 0.30
            twist.angular.z = 1.15

        elif self.strategy == "matador":
            # Avanco lento provocativo exibindo apenas a capa esquerda (90 deg)
            self.set_state("BUSCA_MATADOR")
            self.set_flags(self.HALF_PI, 0.0)
            twist.linear.x = 0.13
            twist.angular.z = -0.25

        elif self.strategy == "woodpecker":
            # Pica-pau: pulsos curtos de 220ms andando + 160ms parado lendo sensores e batendo bandeiras
            cycle = match_dt % 0.38
            if cycle < 0.22:
                self.set_state("BUSCA_PULSO")
                self.set_flags(self.HALF_PI, self.HALF_PI)
                twist.linear.x = 0.34
                # Leve zigue-zague alternado a cada pulso
                pulse_idx = int(match_dt / 0.38)
                twist.angular.z = 0.8 if (pulse_idx % 2 == 0) else -0.8
            else:
                self.set_state("BUSCA_PAUSA")
                self.set_flags(0.0, 0.0)
                twist.linear.x = 0.0
                twist.angular.z = 0.0

        elif self.strategy == "emboscada":
            # Apos a espera inicial, patrulha cautelosa com bandeiras abertas
            self.set_state("BUSCA_CAUTELOSA")
            self.set_flags(self.HALF_PI, self.HALF_PI)
            twist.linear.x = 0.18
            twist.angular.z = 0.45

        else:  # padrao (Modo 1 original)
            self.set_state("BUSCA")
            self.set_flags(0.0, 0.0)
            twist.linear.x = self.v_search
            twist.angular.z = 0.0

        self.pub_vel.publish(twist)

    def stop(self):
        self.pub_vel.publish(Twist())


def main():
    rospy.init_node("sumo_controller_v1")
    ctrl = SumoControllerV1()

    use_tty = HAS_TTY and ctrl.interactive_keys
    settings = None
    if use_tty:
        settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        print(STANDALONE_HELP)
        print(f"[{ctrl.ns}] Estado: {ctrl.state} | Estrategia: {ctrl.strategy}")

    rate = rospy.Rate(50)
    try:
        while not rospy.is_shutdown():
            if use_tty and select.select([sys.stdin], [], [], 0.0)[0]:
                k = sys.stdin.read(1).lower()
                if k == "s":
                    ctrl.set_active(not ctrl.active)
                    print(f"[{ctrl.ns}] {'ATIVADO' if ctrl.active else 'PAUSADO'}")
                elif k == "e":
                    ctrl.set_strategy_name("next")
                    print(f"[{ctrl.ns}] Estrategia alterada para: {ctrl.strategy.upper()}")
                elif k == "b":
                    down = ctrl.flag_targets[0] < 0.5
                    angle = math.pi / 2.0 if down else 0.0
                    ctrl.set_flags(angle, angle, force=True)
                    print(f"[{ctrl.ns}] Bandeiras: {'ABERTAS (90°)' if down else 'LEVANTADAS (0°)'}")
                elif k in ("q", "\x03"):
                    break
            ctrl.step()
            rate.sleep()
    finally:
        ctrl.stop()
        if use_tty and settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
