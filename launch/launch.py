from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="rmcs_localization",
            executable="rmcs_localization",
            parameters=[
                [
                    FindPackageShare("rmcs_localization"),
                    "/config",
                    "/localization.yaml",
                ],
                {
                    "map_path": [
                        FindPackageShare("rmcs_localization"),
                        "/map/tcd-train.pcd",
                    ],
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                },
            ],
            output="screen",
            respawn=True,
            respawn_delay=1.0,
        )
    ])
