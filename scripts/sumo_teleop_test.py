#!/usr/bin/env python3
import math
import select
import sys
import termios
import tty
import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray, Float64, Int32MultiArray

HELP = """
============================================================
   TESTE INTERATIVO — ROBO MINI-SUMO 500g (v0.1)
============================================================
Movimentacao:
  w / s : Frente / Re
  a / d : Girar Esquerda / Direita
  x     : Parar rodas

Controle das Bandeiras (0 deg = Cima | 90 deg = Aberta):
  1     : Alternar Bandeira Esquerda (Cima <-> Baixo)
  2     : Alternar Bandeira Direita  (Cima <-> Baixo)
  espaco: Alternar Ambas as Bandeiras

Outros:
  p     : Imprimir leitura atual dos 5 sensores de oponente + 4 de borda
  q     : Sair (para o robo)
============================================================
"""


def get_key(settings, timeout=0.1):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    key = sys.stdin.read(1) if rlist else ""
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main():
    rospy.init_node("sumo_teleop_test")
    ns = rospy.get_param("~robot_ns", "sumo1").strip("/")

    pub_vel = rospy.Publisher(f"/{ns}/cmd_vel", Twist, queue_size=5)
    pub_fl = rospy.Publisher(f"/{ns}/flags/left", Float64, queue_size=5)
    pub_fr = rospy.Publisher(f"/{ns}/flags/right", Float64, queue_size=5)

    latest_opp = [0.80] * 5
    latest_brd = [0] * 4

    def opp_cb(msg):
        latest_opp[:] = list(msg.data)

    def brd_cb(msg):
        latest_brd[:] = list(msg.data)

    rospy.Subscriber(f"/{ns}/opponent_sensors", Float32MultiArray, opp_cb, queue_size=1)
    rospy.Subscriber(f"/{ns}/border_sensors", Int32MultiArray, brd_cb, queue_size=1)

    settings = termios.tcgetattr(sys.stdin)
    flag_l_down = False
    flag_r_down = False
    lin_speed = 0.45
    ang_speed = 4.0

    print(HELP)
    print(f"Controlando namespace: /{ns}")

    try:
        while not rospy.is_shutdown():
            key = get_key(settings)
            if not key:
                continue
            key = key.lower()
            twist = Twist()

            if key == "w":
                twist.linear.x = lin_speed
                pub_vel.publish(twist)
            elif key == "s":
                twist.linear.x = -lin_speed
                pub_vel.publish(twist)
            elif key == "a":
                twist.angular.z = ang_speed
                pub_vel.publish(twist)
            elif key == "d":
                twist.angular.z = -ang_speed
                pub_vel.publish(twist)
            elif key == "x":
                pub_vel.publish(Twist())
            elif key == "1":
                flag_l_down = not flag_l_down
                pub_fl.publish(Float64(math.pi / 2 if flag_l_down else 0.0))
                print(f"Bandeira Esquerda: {'ABAIXADA (90 deg)' if flag_l_down else 'LEVANTADA (0 deg)'}")
            elif key == "2":
                flag_r_down = not flag_r_down
                pub_fr.publish(Float64(math.pi / 2 if flag_r_down else 0.0))
                print(f"Bandeira Direita:  {'ABAIXADA (90 deg)' if flag_r_down else 'LEVANTADA (0 deg)'}")
            elif key == " ":
                target = not (flag_l_down and flag_r_down)
                flag_l_down = target
                flag_r_down = target
                angle = math.pi / 2 if target else 0.0
                pub_fl.publish(Float64(angle))
                pub_fr.publish(Float64(angle))
                print(f"Ambas Bandeiras:   {'ABAIXADAS (90 deg)' if target else 'LEVANTADAS (0 deg)'}")
            elif key == "p":
                opp_str = ", ".join(f"{v:.2f}m" for v in latest_opp)
                print(f"Oponente [FL,FC,FR,SL,SR]: [{opp_str}] | Borda [FL,FR,RL,RR]: {latest_brd}")
            elif key in ("q", "\x03"):
                pub_vel.publish(Twist())
                break
    finally:
        pub_vel.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
