"""저장 지도, Nav2 계획/제어 서버와 RViz를 시스템 ROS Jazzy로 실행한다."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    folder = Path(__file__).resolve().parent
    params = str(folder / "config" / "fabmover_nav2.yaml")
    sim_time = {"use_sim_time": True}

    # 팀 지도 YAML의 image 경로는 해당 YAML을 기준으로 해석되므로 PGM을 따로 복사하지 않습니다.
    map_arg = DeclareLaunchArgument("map", default_value=str(folder / "maps" / "fabmover_map_named.yaml"))
    # map_server가 PGM과 메타데이터를 읽어 /map을 발행한다.
    servers = [
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[sim_time, {"yaml_filename": ParameterValue(LaunchConfiguration("map"), value_type=str)}],
             output="screen"),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[params, sim_time], output="screen"),
        # 공유 /cmd_vel의 다른 로봇 명령이 FABMOVER에 전달되지 않도록 토픽을 분리한다.
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=[params, sim_time],
             remappings=[("cmd_vel", "/fabmover_01/cmd_vel")], output="screen"),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=[params, sim_time, {
                 "default_nav_to_pose_bt_xml": str(folder / "config" / "fabmover_nav2_tree.xml"),
             }], output="screen"),
    ]

    # 설치된 Nav2의 RViz 패널이 찾는 이름으로 lifecycle 관리자를 제공한다.
    managers = [
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization",
             parameters=[sim_time, {"autostart": True, "node_names": ["map_server"]}],
             output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation",
             parameters=[sim_time, {
                 "autostart": True, "node_names": ["planner_server", "controller_server", "bt_navigator"],
             }], output="screen"),
    ]
    rviz = Node(package="rviz2", executable="rviz2", name="rviz2",
                arguments=["-d", str(folder / "config" / "fabmover_navigation.rviz")],
                parameters=[sim_time], output="screen")
    return LaunchDescription([map_arg, *servers, *managers, rviz])
