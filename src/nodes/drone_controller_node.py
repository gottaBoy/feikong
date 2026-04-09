#!/usr/bin/env python3
"""ROS 2 Node: Drone Controller

Wraps the MAVSDK-based drone controller as a ROS 2 node.
Receives mission commands, executes flight, publishes status.

Topics:
  Subscribe: /feikong/drone/{id}/mission  (std_msgs/String, JSON)
  Publish:   /feikong/drone/{id}/status   (std_msgs/String, JSON)
"""

from __future__ import annotations

import asyncio
import json
import logging

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from feikong.flight.drone import Drone

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class DroneControllerNode(Node):

    def __init__(self) -> None:
        super().__init__("drone_controller_node")
        self.declare_parameter("drone_id", 0)
        self.declare_parameter("grpc_port", 50051)
        self.declare_parameter("connection", "udp://:14540")

        self.drone_id = self.get_parameter("drone_id").value
        grpc_port = self.get_parameter("grpc_port").value
        self.connection = self.get_parameter("connection").value

        self.drone = Drone(drone_id=self.drone_id, grpc_port=grpc_port)

        self.mission_sub = self.create_subscription(
            String, f"/feikong/drone/{self.drone_id}/mission",
            self.on_mission, 10)
        self.status_pub = self.create_publisher(
            String, f"/feikong/drone/{self.drone_id}/status", 10)

        self.status_timer = self.create_timer(1.0, self.publish_status)
        self._loop = asyncio.new_event_loop()
        self._connected = False

        self.get_logger().info(f"DroneControllerNode id={self.drone_id}")

    def connect(self) -> None:
        self._loop.run_until_complete(self.drone.connect(self.connection))
        self._connected = True

    def on_mission(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error("Invalid mission JSON")
            return

        action = cmd.get("action", "")
        self.get_logger().info(f"Mission: {action}")

        if action == "arm_takeoff":
            alt = cmd.get("altitude", 3.0)
            self._loop.run_until_complete(self._arm_and_takeoff(alt))
        elif action == "goto":
            x, y, z = cmd["x"], cmd["y"], cmd["z"]
            yaw = cmd.get("yaw", 0.0)
            self._loop.run_until_complete(self.drone.goto_local(x, y, z, yaw))
        elif action == "orbit":
            from feikong.flight.orbit import execute_orbit
            center = (cmd["cx"], cmd["cy"], cmd["cz"])
            self._loop.run_until_complete(execute_orbit(self.drone, center))
        elif action == "land":
            self._loop.run_until_complete(self.drone.land())
        elif action == "rtl":
            self._loop.run_until_complete(self.drone.return_home())

    async def _arm_and_takeoff(self, alt: float) -> None:
        await self.drone.arm()
        await self.drone.takeoff(alt)

    def publish_status(self) -> None:
        status = {
            "drone_id": self.drone_id,
            "armed": self.drone.state.armed,
            "in_air": self.drone.state.in_air,
            "position": list(self.drone.state.position),
            "battery_pct": self.drone.state.battery_pct,
            "connected": self._connected,
        }
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DroneControllerNode()

    try:
        node.connect()
    except Exception as e:
        node.get_logger().error(f"Connection failed: {e}")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
