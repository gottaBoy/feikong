"""Launch file: Multi-drone simulation (6 drones, 3 cranes).

Starts Gazebo + 6 SITL instances + all ROS 2 nodes.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    num_drones = 6
    base_port = 14540
    base_grpc = 50051

    actions = [
        DeclareLaunchArgument("world", default_value="simulation/worlds/steel_warehouse.world"),

        # Gazebo
        ExecuteProcess(
            cmd=["gazebo", "--verbose", LaunchConfiguration("world"),
                 "-s", "libgazebo_ros_factory.so"],
            output="screen",
        ),

        # Start 6 SITL instances
        TimerAction(
            period=3.0,
            actions=[
                ExecuteProcess(
                    cmd=["bash", "ardupilot_cfg/start_sitl.sh", str(num_drones), str(base_port)],
                    output="screen",
                ),
            ],
        ),
    ]

    # Drone controller nodes (staggered start)
    drone_nodes = []
    for i in range(num_drones):
        drone_nodes.append(
            Node(
                package="feikong",
                executable="drone_controller_node.py",
                name=f"drone_{i}",
                parameters=[{
                    "drone_id": i,
                    "grpc_port": base_grpc + i,
                    "connection": f"udp://:{base_port + i * 10}",
                }],
                output="screen",
            )
        )

    actions.append(TimerAction(period=15.0, actions=drone_nodes))

    # Core nodes
    actions.append(TimerAction(
        period=20.0,
        actions=[
            Node(
                package="feikong",
                executable="crane_monitor_node.py",
                name="crane_monitor",
                parameters=[{"crane_ids": ["1", "2", "3"]}],
                output="screen",
            ),
            Node(
                package="feikong",
                executable="scheduler_node.py",
                name="scheduler",
                parameters=[{
                    "num_drones": num_drones,
                    "active_drones": [0, 1, 2],
                    "standby_drones": [3, 4, 5],
                }],
                output="screen",
            ),
            Node(
                package="feikong",
                executable="vision_node.py",
                name="vision",
                output="screen",
            ),
        ],
    ))

    return LaunchDescription(actions)
