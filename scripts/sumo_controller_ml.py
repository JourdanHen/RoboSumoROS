#!/usr/bin/env python3
import math
import os
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from stable_baselines3 import PPO
from std_msgs.msg import Float32MultiArray, Float64, Int32MultiArray, String


class SumoMLController:
    """
    No ROS de inferencia do Controlador de Machine Learning (PPO treinado).
    Plug-and-play com sumo_arena.py, sumo_monitor.py e sumo_referee.py!
    """

    HALF_PI = math.pi / 2.0

    def __init__(self):
        self.ns = rospy.get_param("~robot_ns", "sumo1").strip("/")
        self.active = bool(rospy.get_param("~auto_start", False))
        default_model = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "rl",
            "models",
            "ppo_sumo_latest.zip",
        )
        self.model_path = rospy.get_param("~model_path", default_model)

        if not os.path.exists(self.model_path):
            rospy.logerr(
                "[%s] Modelo PPO nao encontrado em: %s. Treine primeiro com rl/train_ppo.py!",
                self.ns,
                self.model_path,
            )
            raise FileNotFoundError(self.model_path)

        self.model = PPO.load(self.model_path, device="cpu")
        rospy.loginfo("[%s] Modelo PPO carregado: %s", self.ns, self.model_path)

        self.opp = [0.80] * 5
        self.border = [0] * 4
        self.flags = [0.0, 0.0]
        self.prev_vw = [0.0, 0.0]
        self.state = "ML_ATIVO" if self.active else "PARADO"

        self.pub_vel = rospy.Publisher(f"/{self.ns}/cmd_vel", Twist, queue_size=5)
        self.pub_fl = rospy.Publisher(f"/{self.ns}/flags/left", Float64, queue_size=5, latch=True)
        self.pub_fr = rospy.Publisher(f"/{self.ns}/flags/right", Float64, queue_size=5, latch=True)
        self.pub_state = rospy.Publisher(f"/{self.ns}/controller_state", String, queue_size=5, latch=True)
        self.pub_strat = rospy.Publisher(f"/{self.ns}/active_strategy", String, queue_size=5, latch=True)

        self.pub_state.publish(String(self.state))
        self.pub_strat.publish(String("ml_ppo"))

        rospy.Subscriber(f"/{self.ns}/opponent_sensors", Float32MultiArray, self._opp_cb, queue_size=1)
        rospy.Subscriber(f"/{self.ns}/border_sensors", Int32MultiArray, self._brd_cb, queue_size=1)
        rospy.Subscriber(f"/{self.ns}/joint_states", JointState, self._joint_cb, queue_size=1)
        rospy.Subscriber("/sumo_arena/command", String, self._cmd_cb, queue_size=10)
        rospy.Subscriber(f"/{self.ns}/ctrl_cmd", String, self._cmd_cb, queue_size=10)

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

    def _cmd_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd in ("start", "resume"):
            self.active = True
            self.state = "ML_ATIVO"
            self.pub_state.publish(String(self.state))
        elif cmd in ("pause", "stop"):
            self.active = False
            self.prev_vw = [0.0, 0.0]
            self.pub_vel.publish(Twist())
            self.state = "PARADO"
            self.pub_state.publish(String(self.state))
        elif cmd == "finish":
            self.active = False
            self.prev_vw = [0.0, 0.0]
            self.pub_vel.publish(Twist())
            self.state = "FIM_ROUND"
            self.pub_state.publish(String(self.state))
        elif cmd == "reset":
            self.active = False
            self.prev_vw = [0.0, 0.0]
            self.pub_vel.publish(Twist())
            self.pub_fl.publish(Float64(0.0))
            self.pub_fr.publish(Float64(0.0))
            self.state = "PARADO"
            self.pub_state.publish(String(self.state))

    def step(self):
        if not self.active:
            self.pub_vel.publish(Twist())
            return

        opp_norm = [min(max(d / 0.80, 0.0), 1.0) for d in self.opp]
        brd = [float(b) for b in self.border]
        obs = np.array(opp_norm + brd + self.flags + self.prev_vw, dtype=np.float32)

        action, _ = self.model.predict(obs, deterministic=True)
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)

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

    def stop(self):
        self.pub_vel.publish(Twist())


def main():
    rospy.init_node("sumo_controller_ml")
    ctrl = SumoMLController()
    rate = rospy.Rate(20)
    try:
        while not rospy.is_shutdown():
            ctrl.step()
            rate.sleep()
    finally:
        ctrl.stop()


if __name__ == "__main__":
    main()
