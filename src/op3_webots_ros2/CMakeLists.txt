cmake_minimum_required(VERSION 3.5)
project(op3_webots_ros2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf config worlds protos controllers
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/op3_webots_bridge.py scripts/imu_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
