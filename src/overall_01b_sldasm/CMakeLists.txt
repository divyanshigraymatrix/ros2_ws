cmake_minimum_required(VERSION 3.5)
project(overall_01b_sldasm)

# Required for ROS 2 packages
find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

# Install directories (configs, meshes, URDF, launch)
install(
  DIRECTORY config launch meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

