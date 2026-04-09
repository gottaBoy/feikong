"""Launch file: Complete warehouse simulation.

Starts Gazebo with the steel_warehouse world, then launches all ROS 2 nodes.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world_file = LaunchConfiguration("world")

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value="simulation/worlds/steel_warehouse.world",
            description="Path to Gazebo world file",
        ),
        DeclareLaunchArgument("num_cranes", default_value="3"),
        DeclareLaunchArgument("num_drones", default_value="1"),

        # Gazebo
        ExecuteProcess(
            cmd=["gazebo", "--verbose", world_file, "-s", "libgazebo_ros_factory.so"],
            output="screen",
        ),

        # Wait for Gazebo to start, then launch nodes
        TimerAction(
            period=5.0,
            actions=[
                # Crane monitor
                Node(
                    package="feikong",
                    executable="crane_monitor_node.py",
                    name="crane_monitor",
                    parameters=[{"crane_ids": ["1", "2", "3"]}],
                    output="screen",
                ),
                # Scheduler
                Node(
                    package="feikong",
                    executable="scheduler_node.py",
                    name="scheduler",
                    parameters=[{
                        "num_drones": 6,
                        "active_drones": [0, 1, 2],
                        "standby_drones": [3, 4, 5],
                    }],
                    output="screen",
                ),
                # Vision
                Node(
                    package="feikong",
                    executable="vision_node.py",
                    name="vision",
                    parameters=[{
                        "camera_topic": "/drone/camera/image_raw",
                        "confidence_threshold": 0.5,
                    }],
                    output="screen",
                ),
            ],
        ),
    ])
