cmake_minimum_required(VERSION 3.8)
project(fab_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# DeviceJob.action 파일에 정의된 Goal, Result, Feedback을 읽어
# ROS 2에서 사용할 수 있는 메시지와 서비스 인터페이스를 생성하고,
# C++ 및 Python 등에서 사용할 수 있는 코드로 변환
rosidl_generate_interfaces(${PROJECT_NAME} "action/DeviceJob.action" "action/LoadPods.action" "action/UnloadPods.action")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
