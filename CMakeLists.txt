cmake_minimum_required(VERSION 3.0.2)
project(robo_sumo)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  urdf
  xacro
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/sumo_arena.py
  scripts/sumo_batalha6.py
  scripts/sumo_controller_ml.py
  scripts/sumo_controller_v1.py
  scripts/sumo_drive_controller.py
  scripts/sumo_monitor.py
  scripts/sumo_referee.py
  scripts/sumo_sensor_processor.py
  scripts/sumo_teleop_test.py
  scripts/xbox_ros_receiver.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
