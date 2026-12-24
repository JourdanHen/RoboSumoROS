#!/usr/bin/env python3
import math
import random
import time
import gymnasium as gym
import numpy as np
import rospy
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, Float64, Int32MultiArray, String

OPPONENT_STRATEGIES = [
    "padrao",
    "tornado",
    "arco_flanco",
    "matador",
    "woodpecker",
    "emboscada",
]

# Ringues disponiveis em worlds/arena_rl_turbo.world
RL_RINGS = {
    "55":  {"cx": 0.00, "cy":  2.20, "r_ext": 0.275, "max_steps": 180},
    "77":  {"cx": 0.00, "cy":  0.00, "r_ext": 0.385, "max_steps": 220},
    "105": {"cx": 0.00, "cy": -2.30, "r_ext": 0.525, "max_steps": 280},
    "154": {"cx": 2.60, "cy":  0.00, "r_ext": 0.770, "max_steps": 340},
}

# Configuracao dos estagios do curriculo:
# caixa_*   -> caixa 500g no ringue especificado
# combate_* -> 6 estrategias no ringue especificado
# combate   -> sorteia TODOS os 4 ringues (55/77/105/154 cm) + 6 estrategias a cada episodio!
STAGE_CONFIG = {
    "caixa":       {"mode": "caixa",   "rings": ["55"],  "target_name": "alvo_caixa_500g", "ko_margin_target": 0.040},
    "caixa_55":    {"mode": "caixa",   "rings": ["55"],  "target_name": "alvo_caixa_500g", "ko_margin_target": 0.040},
    "caixa_77":    {"mode": "caixa",   "rings": ["77"],  "target_name": "alvo_caixa_500g", "ko_margin_target": 0.040},
    "caixa_105":   {"mode": "caixa",   "rings": ["105"], "target_name": "alvo_caixa_500g", "ko_margin_target": 0.040},
    "caixa_154":   {"mode": "caixa",   "rings": ["154"], "target_name": "alvo_caixa_500g", "ko_margin_target": 0.040},
    "combate_55":  {"mode": "combate", "rings": ["55"],  "target_name": "sumo2",           "ko_margin_target": 0.035},
    "combate_77":  {"mode": "combate", "rings": ["77"],  "target_name": "sumo2",           "ko_margin_target": 0.035},
    "combate_105": {"mode": "combate", "rings": ["105"], "target_name": "sumo2",           "ko_margin_target": 0.035},
    "combate_154": {"mode": "combate", "rings": ["154"], "target_name": "sumo2",           "ko_margin_target": 0.035},
    "combate":     {"mode": "combate", "rings": ["55", "77", "105", "154"], "target_name": "sumo2", "ko_margin_target": 0.035},
}


class SumoGymEnv(gym.Env):
    """
    Ambiente Gymnasium para treinamento de Reinforcement Learning (PPO) do Mini-Sumo 500g.

    Observacao (13 floats):
      [0..4]  : 5 sensores de distancia do oponente normalizados [0, 1] (d / 0.80)
      [5..8]  : 4 sensores de borda branca {0.0, 1.0}
      [9..10] : angulo atual das bandeiras esquerda e direita normalizado [0, 1]
      [11..12]: acao anterior de velocidade linear e angular normalizada [-1, 1]

    Acao continua (4 floats em [-1, 1]):
      [0] : v_linear   -> [-0.50, +0.72] m/s
      [1] : w_angular  -> [-5.5,  +5.5]  rad/s
      [2] : bandeira_l -> [0.0,   pi/2]  rad
      [3] : bandeira_r -> [0.0,   pi/2]  rad
    """

    metadata = {"render_modes": []}
    HALF_PI = math.pi / 2.0
    KO_MARGIN_SELF = 0.035

    def __init__(self, stage: str = "caixa", step_dt: float = 0.05):
        super().__init__()
        if stage not in STAGE_CONFIG:
            raise ValueError(f"stage deve ser 'caixa' ou 'combate', recebido: {stage}")
        self.stage = stage
        self.cfg = STAGE_CONFIG[stage]
        self.active_ring_key = self.cfg["rings"][0]
        self.ring = RL_RINGS[self.active_ring_key]
        self.step_dt = float(step_dt)

        self.observation_space = gym.spaces.Box(
            low=-1.0, high=1.0, shape=(13,), dtype=np.float32
        )
        self.action_space = gym.spaces.Box(
            low=-1.0, high=1.0, shape=(4,), dtype=np.float32
        )

        if not rospy.core.is_initialized():
            rospy.init_node("sumo_rl_env", anonymous=True, disable_signals=True)

        self.opp = [0.80] * 5
        self.border = [0] * 4
        self.flags = [0.0, 0.0]
        self.poses = {}
        self.yaws = {}
        self.prev_vw = [0.0, 0.0]
        self.prev_target_r = 0.0
        self.last_front_push_step = -999
        self.step_count = 0
        self.episode_count = 0
        self.current_opponent_strategy = "caixa_500g"

        self.pub_vel = rospy.Publisher("/sumo1/cmd_vel", Twist, queue_size=5)
        self.pub_fl = rospy.Publisher("/sumo1/flags/left", Float64, queue_size=5)
        self.pub_fr = rospy.Publisher("/sumo1/flags/right", Float64, queue_size=5)
        self.pub_opp_cmd = rospy.Publisher("/sumo2/ctrl_cmd", String, queue_size=5)
        self.pub_opp_strat = rospy.Publisher("/sumo2/set_strategy", String, queue_size=5)

        rospy.Subscriber("/sumo1/opponent_sensors", Float32MultiArray, self._opp_cb, queue_size=1)
        rospy.Subscriber("/sumo1/border_sensors", Int32MultiArray, self._brd_cb, queue_size=1)
        rospy.Subscriber("/sumo1/joint_states", JointState, self._joint_cb, queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self._models_cb, queue_size=1)

        rospy.wait_for_service("/gazebo/set_model_state", timeout=15.0)
        self.set_model_srv = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

        # Aguarda sensores iniciais do Gazebo
        t0 = time.time()
        while "sumo1" not in self.poses and time.time() - t0 < 10.0:
            time.sleep(0.05)

    def _opp_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 5:
            self.opp = list(msg.data[:5])

    def _brd_cb(self, msg: Int32MultiArray):
        if len(msg.data) >= 4:
            self.border = list(msg.data[:4])

    def _joint_cb(self, msg: JointState):
        try:
            il = msg.name.index("joint_bandeira_esquerda")
            ir = msg.name.index("joint_bandeira_direita")
            self.flags = [
                float(np.clip(msg.position[il] / self.HALF_PI, 0.0, 1.0)),
                float(np.clip(msg.position[ir] / self.HALF_PI, 0.0, 1.0)),
            ]
        except ValueError:
            pass

    def _models_cb(self, msg: ModelStates):
        poses = {}
        yaws = {}
        for i, name in enumerate(msg.name):
            p = msg.pose[i].position
            q = msg.pose[i].orientation
            poses[name] = (p.x, p.y)
            yaws[name] = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z),
            )
        self.poses = poses
        self.yaws = yaws

    def _target_alignment(self, target_name: str):
        """Retorna (cos_erro_frente, distancia_m) entre a rampa (+X) do sumo1 e o alvo."""
        if "sumo1" not in self.poses or target_name not in self.poses:
            return 0.0, 9.9
        x1, y1 = self.poses["sumo1"]
        xt, yt = self.poses[target_name]
        dx = xt - x1
        dy = yt - y1
        dist = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)
        yaw1 = self.yaws.get("sumo1", 0.0)
        err = math.atan2(math.sin(bearing - yaw1), math.cos(bearing - yaw1))
        return math.cos(err), dist

    def _move_model(self, name: str, x: float, y: float, z: float, yaw: float):
        st = ModelState()
        st.model_name = name
        st.pose.position.x = x
        st.pose.position.y = y
        st.pose.position.z = z
        st.pose.orientation.z = math.sin(yaw / 2.0)
        st.pose.orientation.w = math.cos(yaw / 2.0)
        self.set_model_srv(st)

    def _wait_sim(self, dt_sim: float):
        start_sim = rospy.Time.now().to_sec()
        start_wall = time.time()
        while not rospy.is_shutdown():
            if rospy.Time.now().to_sec() - start_sim >= dt_sim:
                return
            if time.time() - start_wall > max(1.0, dt_sim * 20.0):
                return
            time.sleep(0.002)

    def _sample_disk(self, cx: float, cy: float, r_max: float, half: str = "any"):
        for _ in range(120):
            r = r_max * math.sqrt(random.random())
            ang = random.uniform(0.0, 2.0 * math.pi)
            x = cx + r * math.cos(ang)
            y = cy + r * math.sin(ang)
            if half == "left" and x > cx - 0.07:
                continue
            if half == "right" and x < cx + 0.07:
                continue
            return x, y
        return cx + (-0.12 if half == "left" else 0.12), cy

    def _get_obs(self) -> np.ndarray:
        opp_norm = [min(max(d / 0.80, 0.0), 1.0) for d in self.opp]
        brd = [float(b) for b in self.border]
        obs = opp_norm + brd + self.flags + self.prev_vw
        return np.array(obs, dtype=np.float32)

    def _dist_to_center(self, name: str) -> float:
        if name not in self.poses:
            return 0.0
        x, y = self.poses[name]
        return math.hypot(x - self.ring["cx"], y - self.ring["cy"])

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.episode_count += 1
        self.step_count = 0
        self.prev_vw = [0.0, 0.0]
        self.last_front_push_step = -999

        # Sorteia o ringue deste episodio (em 'combate' alterna 55/77/105/154 cm!)
        self.active_ring_key = random.choice(self.cfg["rings"])
        self.ring = RL_RINGS[self.active_ring_key]

        # Para ambos e ergue bandeiras do sumo1
        self.pub_vel.publish(Twist())
        self.pub_fl.publish(Float64(0.0))
        self.pub_fr.publish(Float64(0.0))
        self.pub_opp_cmd.publish(String("reset"))

        cx, cy, r_ext = self.ring["cx"], self.ring["cy"], self.ring["r_ext"]
        r_safe = max(0.10, r_ext - 0.115)

        if self.cfg["mode"] == "caixa":
            # Estaciona sumo2 fora e sorteia sumo1 + caixa 500g no ringue da etapa atual
            self._move_model("sumo2", -8.0, 0.0, 0.005, 0.0)
            x1, y1 = self._sample_disk(cx, cy, r_safe, half="any")
            bx, by = x1, y1
            for _ in range(120):
                tx, ty = self._sample_disk(cx, cy, r_safe, half="any")
                if math.hypot(tx - x1, ty - y1) >= 0.17:
                    bx, by = tx, ty
                    break
            self._move_model("sumo1", x1, y1, 0.005, random.uniform(-math.pi, math.pi))
            self._move_model("alvo_caixa_500g", bx, by, 0.052, random.uniform(0.0, math.pi))
            self.current_opponent_strategy = f"caixa_{self.active_ring_key}"
        else:
            # Estaciona caixa fora e sorteia sumo1 (metade esq) vs sumo2 (metade dir) no ringue sorteado
            self._move_model("alvo_caixa_500g", -8.0, 2.0, 0.05, 0.0)
            x1, y1 = self._sample_disk(cx, cy, r_safe, half="left")
            x2, y2 = self._sample_disk(cx, cy, r_safe, half="right")
            yaw1 = random.uniform(-math.pi / 2.0, math.pi / 2.0)
            yaw2 = math.pi + random.uniform(-math.pi / 2.0, math.pi / 2.0)
            self._move_model("sumo1", x1, y1, 0.005, yaw1)
            self._move_model("sumo2", x2, y2, 0.005, yaw2)

            strat = random.choice(OPPONENT_STRATEGIES)
            self.current_opponent_strategy = f"{strat}@{self.active_ring_key}"
            self.pub_opp_strat.publish(String(strat))

        # Aguarda breve estabilizacao fisica + leituras limpas
        self._wait_sim(0.10)
        if self.cfg["mode"] == "combate":
            self.pub_opp_cmd.publish(String("start"))

        self.prev_target_r = self._dist_to_center(self.cfg["target_name"])
        return self._get_obs(), {"opponent": self.current_opponent_strategy}

    def step(self, action):
        self.step_count += 1
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)

        # Mapeamento de acao continua -> atuadores fisicos
        v_lin = float(-0.50 + (act[0] + 1.0) * 0.5 * (0.72 - (-0.50)))
        w_ang = float(act[1] * 5.5)
        fl_rad = float((act[2] + 1.0) * 0.5 * self.HALF_PI)
        fr_rad = float((act[3] + 1.0) * 0.5 * self.HALF_PI)

        twist = Twist()
        twist.linear.x = v_lin
        twist.angular.z = w_ang
        self.pub_vel.publish(twist)
        self.pub_fl.publish(Float64(fl_rad))
        self.pub_fr.publish(Float64(fr_rad))
        self.prev_vw = [float(act[0]), float(act[1])]

        self._wait_sim(self.step_dt)

        obs = self._get_obs()
        r_ext = self.ring["r_ext"]
        max_steps = self.ring["max_steps"]
        target_name = self.cfg["target_name"]
        r_self = self._dist_to_center("sumo1")
        r_target = self._dist_to_center(target_name)
        align, dist_target = self._target_alignment(target_name)

        self_out = r_self > (r_ext + self.KO_MARGIN_SELF)
        target_out = r_target > (r_ext + self.cfg["ko_margin_target"])

        # =====================================================================
        # REWARD SHAPING ANTI-FARMING — Vitoria rapida c/ rampa >> tudo!
        # =====================================================================
        reward = -0.02  # Penalidade por tempo para desencorajar enrolacao

        # 1) Bussola leve de mira frontal (max ~+0.04/step -> impossivel superar +60..+90 da vitoria!)
        if align > 0.50:
            reward += 0.012 * align
        if align > 0.94:
            reward += 0.015

        fc = self.opp[1]
        fl, fr, sl, sr = self.opp[0], self.opp[2], self.opp[3], self.opp[4]
        if fc < 0.72:
            reward += 0.025 * (1.0 - fc / 0.80)
            if v_lin > 0.30:
                reward += 0.015
        elif fl < 0.72 or fr < 0.72:
            reward += 0.008
        elif sl < 0.72 or sr < 0.72:
            reward += 0.004

        # 2) Empurrao proporcional puro com a RAMPA FRONTAL (so pontua por metros reais ate a borda!)
        delta_target_r = r_target - self.prev_target_r
        self.prev_target_r = r_target

        is_front_ramp = (v_lin > 0.15) and (align > 0.75) and (fc < 0.26 or dist_target < 0.21)
        is_centered_ramp = (v_lin > 0.25) and (align > 0.92) and (fc < 0.22 or dist_target < 0.19)

        if delta_target_r > 0.001:
            push_gain = float(min(delta_target_r, 0.08))
            if is_centered_ramp:
                reward += 20.0 * push_gain
                self.last_front_push_step = self.step_count
            elif is_front_ramp:
                reward += 12.0 * push_gain
                self.last_front_push_step = self.step_count
            elif align < 0.30 or v_lin < 0.0:
                reward -= 0.40

        # Penaliza andar de re no meio do ringue (re liberada apenas na borda branca)
        on_border = any(self.border)
        if v_lin < -0.10 and not on_border:
            reward -= 0.08

        # 3) Penalidade forte por pisar na borda branca (reflexo imediato de sobrevivencia)
        if on_border:
            reward -= 0.60

        terminated = False
        truncated = False
        outcome = "ongoing"
        won_with_ramp = (self.step_count - self.last_front_push_step) <= 25

        if target_out and not self_out:
            speed_bonus = 0.08 * max(0, max_steps - self.step_count)
            reward += (60.0 + speed_bonus) if won_with_ramp else 15.0
            terminated = True
            outcome = "win_ramp" if won_with_ramp else "win_other"
        elif self_out:
            reward -= 60.0
            terminated = True
            outcome = "loss"
        elif self.step_count >= max_steps:
            reward -= 10.0  # Penalidade explicita por timeout (acaba com o cozimento!)
            truncated = True
            outcome = "timeout"

        if terminated or truncated:
            self.pub_vel.publish(Twist())
            self.pub_opp_cmd.publish(String("finish"))

        info = {
            "outcome": outcome,
            "opponent": self.current_opponent_strategy,
            "r_self": r_self,
            "r_target": r_target,
        }
        return obs, float(reward), terminated, truncated, info

    def close(self):
        self.pub_vel.publish(Twist())
        self.pub_opp_cmd.publish(String("pause"))
