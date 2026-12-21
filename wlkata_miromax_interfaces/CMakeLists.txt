cmake_minimum_required(VERSION 3.8)
project(wlkata_miromax_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GoJoints.srv"
  "srv/SetGripper.srv"
)

install(FILES LICENSE README.md README.zh-CN.md README.ko.md
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
