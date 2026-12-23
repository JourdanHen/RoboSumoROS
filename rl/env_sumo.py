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

# Configuracao dos 2 estagios do curriculo (em worlds/arena_rl_turbo.world):
# caixa   -> menor ringue (Ø 55 cm, centro 0.0, 2.20)
# combate -> maior ringue (Ø 154 cm, centro 2.60, 0.00)
STAGE_CONFIG = {
    "caixa": {
        "cx": 0.00,
        "cy": 2.20,
        "r_ext": 0.275,
        "target_name": "alvo_caixa_500g",
        "ko_margin_target": 0.040,
        "max_steps": 260,  # ~13s de tempo simulado a 20 Hz
    },
    "combate": {
        "cx": 2.60,
        "cy": 0.00,
        "r_ext": 0.770,
        "target_name": "sumo2",
        "ko_margin_target": 0.035,
        "max_steps": 400,  # ~20s de tempo simulado a 20 Hz
    },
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
        self.prev_vw = [0.0, 0.0]
        self.prev_target_r = 0.0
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
        self.poses = {
            name: (msg.pose[i].position.x, msg.pose[i].position.y)
            for i, name in enumerate(msg.name)
        }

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
        return math.hypot(x - self.cfg["cx"], y - self.cfg["cy"])

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.episode_count += 1
        self.step_count = 0
        self.prev_vw = [0.0, 0.0]

        # Para ambos e ergue bandeiras do sumo1
        self.pub_vel.publish(Twist())
        self.pub_fl.publish(Float64(0.0))
        self.pub_fr.publish(Float64(0.0))
        self.pub_opp_cmd.publish(String("reset"))

        cx, cy, r_ext = self.cfg["cx"], self.cfg["cy"], self.cfg["r_ext"]
        r_safe = max(0.10, r_ext - 0.115)

        if self.stage == "caixa":
            # Estaciona sumo2 fora e sorteia sumo1 + caixa 500g no menor ringue (55cm)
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
            self.current_opponent_strategy = "caixa_500g"
        else:
            # Estaciona caixa fora e sorteia sumo1 (metade esq) vs sumo2 (metade dir) no ringue grande (154cm)
            self._move_model("alvo_caixa_500g", -8.0, 2.0, 0.05, 0.0)
            x1, y1 = self._sample_disk(cx, cy, r_safe, half="left")
            x2, y2 = self._sample_disk(cx, cy, r_safe, half="right")
            yaw1 = random.uniform(-math.pi / 2.0, math.pi / 2.0)
            yaw2 = math.pi + random.uniform(-math.pi / 2.0, math.pi / 2.0)
            self._move_model("sumo1", x1, y1, 0.005, yaw1)
            self._move_model("sumo2", x2, y2, 0.005, yaw2)

            strat = random.choice(OPPONENT_STRATEGIES)
            self.current_opponent_strategy = strat
            self.pub_opp_strat.publish(String(strat))

        # Aguarda breve estabilizacao fisica + leituras limpas
        self._wait_sim(0.10)
        if self.stage == "combate":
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
        r_ext = self.cfg["r_ext"]
        r_self = self._dist_to_center("sumo1")
        r_target = self._dist_to_center(self.cfg["target_name"])

        self_out = r_self > (r_ext + self.KO_MARGIN_SELF)
        target_out = r_target > (r_ext + self.cfg["ko_margin_target"])

        # Reward shaping
        reward = -0.01  # Pequena penalidade por tempo p/ incentivar acao decisiva

        # Recompensa por empurrar o alvo para mais perto da borda externa
        delta_target_r = r_target - self.prev_target_r
        reward += 2.5 * float(np.clip(delta_target_r, -0.05, 0.08))
        self.prev_target_r = r_target

        # Recompensa por alinhar e aproximar o oponente no sensor central (FC)
        fc = self.opp[1]
        if fc < 0.72:
            reward += 0.08 * (1.0 - fc / 0.80)
            if v_lin > 0.25:
                reward += 0.04  # Bonus por atacar quando alinhado!
        elif min(self.opp) < 0.72:
            reward += 0.02

        # Penalidade por pisar na borda branca (ensina sobrevivencia)
        if any(self.border):
            reward -= 0.25

        terminated = False
        truncated = False
        outcome = "ongoing"

        if target_out and not self_out:
            reward += 15.0
            terminated = True
            outcome = "win"
        elif self_out:
            reward -= 15.0
            terminated = True
            outcome = "loss"
        elif self.step_count >= self.cfg["max_steps"]:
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
