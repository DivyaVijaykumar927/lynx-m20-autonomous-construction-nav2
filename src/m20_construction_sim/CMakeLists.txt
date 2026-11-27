cmake_minimum_required(VERSION 3.8)
project(m20_construction_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf worlds meshes config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/odom_to_tf.py scripts/yolo_detector_node.py scripts/lidar_yolo_fusion_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
