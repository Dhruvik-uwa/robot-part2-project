from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    config = PathJoinSubstitution(
        [FindPackageShare("team15_part2"), "config", "mission.yaml"]
    )

    return LaunchDescription(
        [
            Node(
                package="team15_part2",
                executable="nmea_gps_node",
                name="gps_nmea_bridge",
                output="screen",
                parameters=[config],
            ),
            Node(
                package="team15_part2",
                executable="mission_controller",
                name="mission_controller",
                output="screen",
                parameters=[config],
            )
        ]
    )
