from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("monocular_vo")
    params_file = PathJoinSubstitution([package_share, "config", "params.yaml"])
    rviz_config = PathJoinSubstitution([package_share, "rviz", "vo.rviz"])

    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2 with the visual odometry displays.",
            ),
            Node(
                package="monocular_vo",
                executable="vo_node",
                name="vo_node",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                condition=IfCondition(use_rviz),
                output="screen",
            ),
        ]
    )
