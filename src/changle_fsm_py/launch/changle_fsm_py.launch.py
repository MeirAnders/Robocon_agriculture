"""Launch file for ROBOCON 2026 Changle Weiyang Python YASMIN 6.1.4 FSM."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("changle_fsm_py")
    default_params = os.path.join(pkg_share, "config", "field_params.yaml")

    team_color_arg = DeclareLaunchArgument(
        "team_color",
        default_value="red",
        description="Team side: 'red' or 'blue'",
    )
    retry_mode_arg = DeclareLaunchArgument(
        "retry_mode",
        default_value="false",
        description="Set true when resuming after a referee-approved retry (Rule 4.4)",
    )
    max_carry_arg = DeclareLaunchArgument(
        "max_carry_capacity",
        default_value="1",
        description="Max coiled vines carried per trip (1..5, Rule 4.3.6)",
    )
    use_mock_sim_arg = DeclareLaunchArgument(
        "use_mock_sim",
        default_value="true",
        description="Launch built-in mock robot simulator for dry-run testing",
    )
    use_viewer_arg = DeclareLaunchArgument(
        "use_viewer",
        default_value="true",
        description="Launch yasmin_viewer web server (http://localhost:5000)",
    )

    fsm_node = Node(
        package="changle_fsm_py",
        executable="changle_fsm_node",
        name="changle_fsm_node",
        output="screen",
        parameters=[
            default_params,
            {
                "team_color": LaunchConfiguration("team_color"),
                "retry_mode": LaunchConfiguration("retry_mode"),
                "max_carry_capacity": LaunchConfiguration("max_carry_capacity"),
            },
        ],
    )

    mock_sim_node = Node(
        package="changle_fsm_py",
        executable="mock_robot_sim",
        name="changle_mock_robot_sim",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_mock_sim")),
    )

    viewer_node = Node(
        package="yasmin_viewer",
        executable="yasmin_viewer_node",
        name="yasmin_viewer_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_viewer")),
    )

    return LaunchDescription(
        [
            team_color_arg,
            retry_mode_arg,
            max_carry_arg,
            use_mock_sim_arg,
            use_viewer_arg,
            mock_sim_node,
            viewer_node,
            fsm_node,
        ]
    )
