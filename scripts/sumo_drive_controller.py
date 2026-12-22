#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64


class SumoDriveController:
    """
    Conversor cinematico diferencial (/cmd_vel -> velocidade angular das rodas)
    e controle independente dos servos das duas bandeiras laterais.
    Opera dentro do namespace do robo (ex.: /sumo1/...).
    """

    FLAG_MIN = 0.0       # Levantada verticalmente para cima (largada 10x10 cm)
    FLAG_MAX = 1.570796  # Abaixada 90 graus na horizontal

    def __init__(self):
        self.wheel_radius = rospy.get_param("~wheel_radius", 0.016)
        self.wheel_separation = rospy.get_param("~wheel_separation", 0.082)

        self.left_flag_pos = self.FLAG_MIN
        self.right_flag_pos = self.FLAG_MIN

        self.pub_wheel_left = rospy.Publisher(
            "roda_esquerda_controller/command", Float64, queue_size=5
        )
        self.pub_wheel_right = rospy.Publisher(
            "roda_direita_controller/command", Float64, queue_size=5
        )
        self.pub_flag_left = rospy.Publisher(
            "bandeira_esquerda_controller/command", Float64, queue_size=5, latch=True
        )
        self.pub_flag_right = rospy.Publisher(
            "bandeira_direita_controller/command", Float64, queue_size=5, latch=True
        )

        # Garante que as duas bandeiras iniciem erguidas para cima (0.0 rad)
        self.publish_flags()

        rospy.Subscriber("cmd_vel", Twist, self.cmd_vel_cb, queue_size=5)
        rospy.Subscriber("flags/left", Float64, self.flag_left_cb, queue_size=5)
        rospy.Subscriber("flags/right", Float64, self.flag_right_cb, queue_size=5)
        rospy.Subscriber("flags/both", Float64, self.flag_both_cb, queue_size=5)

        rospy.loginfo(
            "[%s] Drive diferencial + bandeiras pronto (bandeiras erguidas em 0.0 rad).",
            rospy.get_namespace(),
        )

    @classmethod
    def clamp_flag(cls, angle: float) -> float:
        return max(cls.FLAG_MIN, min(cls.FLAG_MAX, float(angle)))

    def publish_flags(self):
        self.pub_flag_left.publish(Float64(self.left_flag_pos))
        self.pub_flag_right.publish(Float64(self.right_flag_pos))

    def cmd_vel_cb(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z
        w_left = (v - w * self.wheel_separation / 2.0) / self.wheel_radius
        w_right = (v + w * self.wheel_separation / 2.0) / self.wheel_radius
        self.pub_wheel_left.publish(Float64(w_left))
        self.pub_wheel_right.publish(Float64(w_right))

    def flag_left_cb(self, msg: Float64):
        self.left_flag_pos = self.clamp_flag(msg.data)
        self.pub_flag_left.publish(Float64(self.left_flag_pos))

    def flag_right_cb(self, msg: Float64):
        self.right_flag_pos = self.clamp_flag(msg.data)
        self.pub_flag_right.publish(Float64(self.right_flag_pos))

    def flag_both_cb(self, msg: Float64):
        angle = self.clamp_flag(msg.data)
        self.left_flag_pos = angle
        self.right_flag_pos = angle
        self.publish_flags()


if __name__ == "__main__":
    rospy.init_node("sumo_drive_controller")
    SumoDriveController()
    rospy.spin()
