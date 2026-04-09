"""Camera interface abstraction.

Simulation: subscribes to Gazebo camera ROS topic.
Real hardware: opens camera device via OpenCV.
Upper layers use the same API regardless of backend.
"""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from typing import Optional

import cv2
import numpy as np

logger = logging.getLogger(__name__)


class CameraBase(ABC):
    """Abstract camera interface."""

    @abstractmethod
    def grab(self) -> Optional[np.ndarray]:
        """Capture one frame. Returns BGR numpy array or None."""

    @abstractmethod
    def close(self) -> None:
        """Release resources."""


class SimCamera(CameraBase):
    """Simulation camera — subscribes to a ROS 2 image topic.

    Requires rclpy to be initialized in the calling process.
    """

    def __init__(self, topic: str = "/drone/camera/image_raw") -> None:
        self._topic = topic
        self._latest_frame: Optional[np.ndarray] = None
        self._node = None
        self._sub = None

    def start(self) -> None:
        import rclpy
        from cv_bridge import CvBridge
        from sensor_msgs.msg import Image

        if not rclpy.ok():
            rclpy.init()

        self._bridge = CvBridge()
        self._node = rclpy.create_node("feikong_camera")
        self._sub = self._node.create_subscription(Image, self._topic, self._on_image, 1)
        logger.info("SimCamera subscribed to %s", self._topic)

    def _on_image(self, msg) -> None:
        self._latest_frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def grab(self) -> Optional[np.ndarray]:
        if self._node:
            import rclpy
            rclpy.spin_once(self._node, timeout_sec=0.1)
        return self._latest_frame

    def close(self) -> None:
        if self._node:
            self._node.destroy_node()


class DeviceCamera(CameraBase):
    """Real hardware camera via OpenCV VideoCapture."""

    def __init__(self, device: int | str = 0, width: int = 3840, height: int = 2160) -> None:
        self._cap = cv2.VideoCapture(device)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self._cap.isOpened():
            raise RuntimeError(f"Cannot open camera device {device}")
        logger.info("DeviceCamera opened device %s (%dx%d)", device, width, height)

    def grab(self) -> Optional[np.ndarray]:
        ret, frame = self._cap.read()
        return frame if ret else None

    def close(self) -> None:
        self._cap.release()
