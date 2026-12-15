cmake_minimum_required(VERSION 3.8)
project(robot_patrol_base)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

add_library(patrol_kinematic src/kinematic_4wd.cpp)
target_include_directories(patrol_kinematic PUBLIC include)

add_library(patrol_udp src/udp_link.cpp)
target_include_directories(patrol_udp PUBLIC include)

add_executable(stm32_base_node src/stm32_base_node.cpp)
target_include_directories(stm32_base_node PRIVATE include)
target_link_libraries(stm32_base_node patrol_kinematic patrol_udp)
ament_target_dependencies(
  stm32_base_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
)

install(
  TARGETS stm32_base_node patrol_kinematic patrol_udp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch stm32_firmware_ref DESTINATION share/${PROJECT_NAME})

ament_package()
