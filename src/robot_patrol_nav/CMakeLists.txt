cmake_minimum_required(VERSION 3.8)
project(robot_patrol_nav)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/patrol_waypoints.py
    scripts/patrol_gui.py
    scripts/joystick_teleop.py
    scripts/zed_open_capture_stereo.py
    scripts/generate_campus_route.py
    scripts/ground_truth_odom_relay.py
    scripts/auto_map_route.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
