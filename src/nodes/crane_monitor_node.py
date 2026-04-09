#!/usr/bin/env python3
"""ROS 2 Node: Crane Monitor

Subscribes to crane state topics from Gazebo plugins, maintains crane state machines,
and forwards lifting events to the scheduler.

Topics:
  Subscribe: /crane/{id}/state         (std_msgs/String)
  Publish:   /feikong/crane_event      (std_msgs/String, JSON)
"""

from __future__ import annotations

import json
import logging

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from feikong.crane.crane_state import CraneState, CraneStateMachine

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class CraneMonitorNode(Node):

    def __init__(self) -> None:
        super().__init__("crane_monitor_node")
        self.declare_parameter("crane_ids", ["1", "2", "3"])

        crane_ids = self.get_parameter("crane_ids").value
        self._state_machines: dict[str, CraneStateMachine] = {}

        self._event_pub = self.create_publisher(String, "/feikong/crane_event", 10)

        for cid in crane_ids:
            sm = CraneStateMachine(cid)
            sm.on_transition(self._on_crane_transition)
            self._state_machines[cid] = sm

            self.create_subscription(
                String, f"/crane/{cid}/state",
                lambda msg, crane_id=cid: self._on_state_msg(crane_id, msg),
                10
            )
            self.get_logger().info(f"Monitoring crane {cid}")

    def _on_state_msg(self, crane_id: str, msg: String) -> None:
        """Parse: 'STATE bridge_x trolley_y hoist_z'."""
        parts = msg.data.strip().split()
        state_name = parts[0]
        position = tuple(float(p) for p in parts[1:4]) if len(parts) >= 4 else (0, 0, 0)

        sm = self._state_machines.get(crane_id)
        if not sm:
            return

        try:
            new_state = CraneState[state_name]
        except KeyError:
            return

        if new_state != sm.state:
            sm.update_position(*position)
            sm.transition_to(new_state)

    def _on_crane_transition(self, info, old_state: CraneState, new_state: CraneState) -> None:
        event = {
            "crane_id": info.crane_id,
            "old_state": old_state.name,
            "new_state": new_state.name,
            "position": list(info.position),
            "coil_attached": info.coil_attached,
        }
        msg = String()
        msg.data = json.dumps(event)
        self._event_pub.publish(msg)

        if new_state == CraneState.LIFTING:
            self.get_logger().info(
                f"Crane {info.crane_id} LIFTING at ({info.position[0]:.1f}, "
                f"{info.position[1]:.1f}, {info.position[2]:.1f}) — triggering drone dispatch"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CraneMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
