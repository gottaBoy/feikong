"""PLC interface abstraction.

Simulation: publishes/subscribes ROS 2 topics for crane state.
Real hardware: Modbus TCP client (same API).
"""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from typing import Callable, Optional

from feikong.crane.crane_state import CraneState, CraneStateMachine

logger = logging.getLogger(__name__)


class PlcInterfaceBase(ABC):
    """Abstract PLC interface for crane control signals."""

    @abstractmethod
    def start(self) -> None:
        """Initialize connection to PLC (or ROS topic)."""

    @abstractmethod
    def stop(self) -> None:
        """Shutdown."""

    @abstractmethod
    def get_crane_state(self, crane_id: str) -> Optional[CraneState]:
        """Poll current state of a crane."""

    @abstractmethod
    def on_state_change(self, callback: Callable[[str, CraneState, tuple], None]) -> None:
        """Register callback: callback(crane_id, new_state, position)."""

    @abstractmethod
    def send_command(self, crane_id: str, command: str, **kwargs) -> bool:
        """Send a command to the crane (simulation only)."""


class SimPlcInterface(PlcInterfaceBase):
    """Simulation PLC using ROS 2 topics.

    Publishes:  /crane/{id}/command  (std_msgs/String)
    Subscribes: /crane/{id}/state    (std_msgs/String)
    """

    def __init__(self) -> None:
        self._node = None
        self._publishers: dict[str, object] = {}
        self._subscribers: dict[str, object] = {}
        self._state_machines: dict[str, CraneStateMachine] = {}
        self._callbacks: list[Callable] = []

    def register_crane(self, crane_id: str) -> CraneStateMachine:
        sm = CraneStateMachine(crane_id)
        self._state_machines[crane_id] = sm
        return sm

    def start(self) -> None:
        import rclpy
        from std_msgs.msg import String

        if not rclpy.ok():
            rclpy.init()

        self._node = rclpy.create_node("feikong_plc_interface")

        for crane_id in self._state_machines:
            topic_state = f"/crane/{crane_id}/state"
            topic_cmd = f"/crane/{crane_id}/command"

            self._subscribers[crane_id] = self._node.create_subscription(
                String, topic_state,
                lambda msg, cid=crane_id: self._on_state_msg(cid, msg),
                10
            )
            self._publishers[crane_id] = self._node.create_publisher(String, topic_cmd, 10)
            logger.info("SimPLC: crane %s — sub %s, pub %s", crane_id, topic_state, topic_cmd)

    def _on_state_msg(self, crane_id: str, msg) -> None:
        """Parse state message: 'STATE x y z' (e.g., 'LIFTING 10.0 5.0 3.0')."""
        parts = msg.data.strip().split()
        state_name = parts[0]
        position = tuple(float(p) for p in parts[1:4]) if len(parts) >= 4 else (0, 0, 0)

        try:
            new_state = CraneState[state_name]
        except KeyError:
            logger.warning("Unknown crane state: %s", state_name)
            return

        sm = self._state_machines.get(crane_id)
        if sm:
            old_state = sm.state
            if new_state != old_state:
                sm.transition_to(new_state)
                sm.update_position(*position)
                for cb in self._callbacks:
                    cb(crane_id, new_state, position)

    def stop(self) -> None:
        if self._node:
            self._node.destroy_node()

    def get_crane_state(self, crane_id: str) -> Optional[CraneState]:
        sm = self._state_machines.get(crane_id)
        return sm.state if sm else None

    def on_state_change(self, callback: Callable[[str, CraneState, tuple], None]) -> None:
        self._callbacks.append(callback)

    def send_command(self, crane_id: str, command: str, **kwargs) -> bool:
        from std_msgs.msg import String
        pub = self._publishers.get(crane_id)
        if not pub:
            return False
        msg = String()
        msg.data = command
        pub.publish(msg)
        return True


class ModbusPlcInterface(PlcInterfaceBase):
    """Real hardware PLC via Modbus TCP (placeholder for future implementation)."""

    def __init__(self, host: str = "192.168.1.100", port: int = 502) -> None:
        self._host = host
        self._port = port

    def start(self) -> None:
        raise NotImplementedError("Modbus PLC interface not yet implemented")

    def stop(self) -> None:
        pass

    def get_crane_state(self, crane_id: str) -> Optional[CraneState]:
        raise NotImplementedError

    def on_state_change(self, callback: Callable) -> None:
        raise NotImplementedError

    def send_command(self, crane_id: str, command: str, **kwargs) -> bool:
        raise NotImplementedError
