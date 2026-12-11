cmake_minimum_required(VERSION 3.10)
project(fishbot_description)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

install(DIRECTORY urdf launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  fishbot_description/odom_tf_broadcaster.py
  fishbot_description/rf2o_cov_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
