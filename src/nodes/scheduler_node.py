#!/usr/bin/env python3
"""ROS 2 Node: Scheduler

Listens for crane events, creates missions, dispatches drones.
Bridges the mission queue, dispatcher, and battery manager with ROS 2 topics.

Topics:
  Subscribe: /feikong/crane_event        (std_msgs/String, JSON)
  Subscribe: /feikong/vision/result      (std_msgs/String, JSON)
  Subscribe: /feikong/drone/{id}/status  (std_msgs/String, JSON)
  Publish:   /feikong/drone/{id}/mission (std_msgs/String, JSON)
  Publish:   /feikong/ledger_entry       (std_msgs/String, JSON)
"""

from __future__ import annotations

import asyncio
import json
import logging

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from feikong.crane.crane_state import CraneState
from feikong.flight.safety import SafetyMonitor
from feikong.inventory.coil_ledger import CoilLedger
from feikong.inventory.yard_map import YardMap
from feikong.scheduler.battery import BatteryManager
from feikong.scheduler.mission_queue import Mission, MissionQueue, MissionStatus, MissionType

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class SchedulerNode(Node):

    def __init__(self) -> None:
        super().__init__("scheduler_node")
        self.declare_parameter("num_drones", 6)
        self.declare_parameter("active_drones", [0, 1, 2])
        self.declare_parameter("standby_drones", [3, 4, 5])

        num_drones = self.get_parameter("num_drones").value
        self._active_set = set(self.get_parameter("active_drones").value)
        self._standby_set = set(self.get_parameter("standby_drones").value)

        self._mission_queue = MissionQueue()
        self._safety = SafetyMonitor()
        self._yard_map = YardMap()
        self._ledger = CoilLedger()
        self._battery = BatteryManager()

        for i in range(num_drones):
            self._battery.register_drone(i)

        self._drone_status: dict[int, dict] = {}
        self._drone_publishers: dict[int, object] = {}
        self._pending_missions: dict[str, Mission] = {}

        # Subscribe crane events
        self.create_subscription(String, "/feikong/crane_event", self._on_crane_event, 10)
        # Subscribe vision results
        self.create_subscription(String, "/feikong/vision/result", self._on_vision_result, 10)
        # Ledger publisher
        self._ledger_pub = self.create_publisher(String, "/feikong/ledger_entry", 10)

        # Per-drone subscribers and publishers
        for i in range(num_drones):
            self.create_subscription(
                String, f"/feikong/drone/{i}/status",
                lambda msg, did=i: self._on_drone_status(did, msg), 10)
            self._drone_publishers[i] = self.create_publisher(
                String, f"/feikong/drone/{i}/mission", 10)

        # Dispatch timer
        self.create_timer(0.5, self._dispatch_tick)

        self.get_logger().info(f"SchedulerNode: {num_drones} drones, active={self._active_set}")

    def _on_crane_event(self, msg: String) -> None:
        event = json.loads(msg.data)
        crane_id = event["crane_id"]
        new_state = event["new_state"]
        position = tuple(event["position"])

        self._safety.update_crane_state(
            crane_id, position,
            moving=(new_state in ("POSITIONING", "MOVING"))
        )

        if new_state == "LIFTING":
            loop = asyncio.new_event_loop()
            mission = loop.run_until_complete(
                self._mission_queue.enqueue_lifting_event(crane_id, position)
            )
            loop.close()
            self.get_logger().info(f"New mission {mission.mission_id} for crane {crane_id}")

    def _on_drone_status(self, drone_id: int, msg: String) -> None:
        self._drone_status[drone_id] = json.loads(msg.data)

    def _on_vision_result(self, msg: String) -> None:
        result = json.loads(msg.data)
        mission_id = result.get("mission_id", "")
        coil_id = result.get("coil_id", "")
        confidence = result.get("confidence", 0.0)
        drone_id = result.get("drone_id", -1)

        if coil_id and mission_id in self._pending_missions:
            mission = self._pending_missions[mission_id]
            pos = mission.target_position
            yard_loc = self._yard_map.lookup(pos[0], pos[1], pos[2])
            yard_str = str(yard_loc) if yard_loc else "UNKNOWN"

            entry = self._ledger.record(
                coil_id=coil_id, yard=yard_str, confidence=confidence,
                drone_id=drone_id, crane_id=mission.crane_id, mission_id=mission_id
            )

            ledger_msg = String()
            ledger_msg.data = json.dumps(entry.to_dict())
            self._ledger_pub.publish(ledger_msg)

            self._mission_queue.mark_complete(mission_id, {"coil_id": coil_id})
            del self._pending_missions[mission_id]

            self.get_logger().info(f"Ledger: {coil_id} @ {yard_str} (mission {mission_id})")

    def _dispatch_tick(self) -> None:
        loop = asyncio.new_event_loop()
        mission = loop.run_until_complete(self._mission_queue.dequeue(timeout=0.1))
        loop.close()

        if mission is None:
            return

        # Find available active drone
        available = None
        for did in self._active_set:
            status = self._drone_status.get(did, {})
            if not status.get("in_air", False) or status.get("armed", False):
                if not self._battery.needs_swap(did):
                    available = did
                    break

        if available is None:
            self.get_logger().warning(f"No drone available for {mission.mission_id}")
            return

        self._mission_queue.mark_assigned(mission.mission_id, available)
        self._pending_missions[mission.mission_id] = mission

        cmd = {
            "action": "orbit",
            "cx": mission.target_position[0],
            "cy": mission.target_position[1],
            "cz": mission.target_position[2],
            "mission_id": mission.mission_id,
        }
        msg = String()
        msg.data = json.dumps(cmd)
        self._drone_publishers[available].publish(msg)

        self.get_logger().info(f"Dispatched {mission.mission_id} -> drone {available}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SchedulerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
