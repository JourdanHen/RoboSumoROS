#!/usr/bin/env python3
import numpy as np
import rospy
from sensor_msgs.msg import Image, Range
from std_msgs.msg import Float32MultiArray, Int32MultiArray


class SumoSensorProcessor:
    """
    Consolida os sensores do Mini-Sumo em dois vetores leves prontos para
    o controlador convencional e para o ambiente de Machine Learning (RL):
      - opponent_sensors (Float32MultiArray): [FL, FC, FR, SL, SR] em metros (0.015 a 0.80)
      - border_sensors   (Int32MultiArray):   [FL, FR, RL, RR] (1 = borda branca, 0 = preto)
    """

    DIST_NAMES = [
        "dist_front_left",
        "dist_front_center",
        "dist_front_right",
        "dist_side_left",
        "dist_side_right",
    ]

    LINE_NAMES = [
        "line_front_left",
        "line_front_right",
        "line_rear_left",
        "line_rear_right",
    ]

    def __init__(self):
        self.white_threshold = rospy.get_param("~white_threshold", 180)
        self.max_range = rospy.get_param("~max_range", 0.80)

        self.dist_values = [self.max_range] * len(self.DIST_NAMES)
        self.border_values = [0] * len(self.LINE_NAMES)

        self.pub_opponent = rospy.Publisher(
            "opponent_sensors", Float32MultiArray, queue_size=1
        )
        self.pub_border = rospy.Publisher(
            "border_sensors", Int32MultiArray, queue_size=1
        )

        for idx, name in enumerate(self.DIST_NAMES):
            rospy.Subscriber(
                f"sensors/{name}", Range, self.range_cb, callback_args=idx, queue_size=1
            )

        for idx, name in enumerate(self.LINE_NAMES):
            rospy.Subscriber(
                f"sensors/{name}/image_raw",
                Image,
                self.image_cb,
                callback_args=idx,
                queue_size=1,
            )

        rospy.Timer(rospy.Duration(1.0 / 60.0), self.publish_state)

    def range_cb(self, msg: Range, idx: int):
        val = msg.range
        if np.isnan(val) or np.isinf(val) or val <= 0.0:
            val = self.max_range
        self.dist_values[idx] = float(min(max(val, msg.min_range), self.max_range))

    def image_cb(self, msg: Image, idx: int):
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if buf.size == 0:
            return
        self.border_values[idx] = 1 if float(np.mean(buf)) > self.white_threshold else 0

    def publish_state(self, _event):
        opp_msg = Float32MultiArray(data=list(self.dist_values))
        brd_msg = Int32MultiArray(data=list(self.border_values))
        self.pub_opponent.publish(opp_msg)
        self.pub_border.publish(brd_msg)


if __name__ == "__main__":
    rospy.init_node("sumo_sensor_processor")
    SumoSensorProcessor()
    rospy.spin()
