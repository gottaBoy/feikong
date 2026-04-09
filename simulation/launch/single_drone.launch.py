"""Launch file: Single drone test flight.

Starts Gazebo + 1 SITL instance + drone controller node.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="simulation/worlds/steel_warehouse.world"),

        ExecuteProcess(
            cmd=["gazebo", "--verbose", LaunchConfiguration("world"),
                 "-s", "libgazebo_ros_factory.so"],
            output="screen",
        ),

        TimerAction(
            period=3.0,
            actions=[
                ExecuteProcess(
                    cmd=["bash", "ardupilot_cfg/start_sitl.sh", "1", "14540"],
                    output="screen",
                ),
            ],
        ),

        TimerAction(
            period=10.0,
            actions=[
                Node(
                    package="feikong",
                    executable="drone_controller_node.py",
                    name="drone_0",
                    parameters=[{
                        "drone_id": 0,
                        "grpc_port": 50051,
                        "connection": "udp://:14540",
                    }],
                    output="screen",
                ),
            ],
        ),
    ])
