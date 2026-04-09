#!/usr/bin/env python3
"""ROS 2 Node: Vision Pipeline

Subscribes to camera images, runs YOLO detection + OCR,
publishes recognized coil IDs.

Topics:
  Subscribe: /drone/camera/image_raw      (sensor_msgs/Image)
  Subscribe: /feikong/vision/capture_req   (std_msgs/String, JSON: {drone_id, mission_id})
  Publish:   /feikong/vision/result        (std_msgs/String, JSON: {coil_id, confidence, ...})
"""

from __future__ import annotations

import json
import logging
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from feikong.vision.detector import CoilDetector
from feikong.vision.ocr import CoilOcr

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class VisionNode(Node):

    def __init__(self) -> None:
        super().__init__("vision_node")
        self.declare_parameter("camera_topic", "/drone/camera/image_raw")
        self.declare_parameter("confidence_threshold", 0.5)

        cam_topic = self.get_parameter("camera_topic").value
        self._conf_threshold = self.get_parameter("confidence_threshold").value

        self._bridge = CvBridge()
        self._latest_frame: np.ndarray | None = None

        self._detector = CoilDetector(confidence=self._conf_threshold)
        self._detector.load()
        self._ocr = CoilOcr()
        self._ocr.load()

        self.create_subscription(Image, cam_topic, self._on_image, 1)
        self.create_subscription(String, "/feikong/vision/capture_req", self._on_capture_req, 10)
        self._result_pub = self.create_publisher(String, "/feikong/vision/result", 10)

        self.get_logger().info(f"VisionNode ready, camera: {cam_topic}")

    def _on_image(self, msg: Image) -> None:
        self._latest_frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def _on_capture_req(self, msg: String) -> None:
        """On capture request, run detection + OCR on latest frame."""
        try:
            req = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        if self._latest_frame is None:
            self._publish_result(req, "", 0.0, "no_frame")
            return

        frame = self._latest_frame.copy()
        t0 = time.time()

        coils = self._detector.detect_coils(frame)
        if not coils:
            self._publish_result(req, "", 0.0, "no_detection")
            return

        best_coil = max(coils, key=lambda d: d.area)
        crop = best_coil.crop(frame)
        ocr_result = self._ocr.read(crop)

        latency_ms = (time.time() - t0) * 1000
        self.get_logger().info(
            f"OCR: '{ocr_result.text}' conf={ocr_result.confidence:.2f} latency={latency_ms:.0f}ms"
        )

        self._publish_result(
            req, ocr_result.text, ocr_result.confidence, "ok",
            bbox=list(best_coil.bbox), latency_ms=latency_ms
        )

    def _publish_result(self, req: dict, coil_id: str, confidence: float, status: str, **kwargs) -> None:
        result = {
            "drone_id": req.get("drone_id", -1),
            "mission_id": req.get("mission_id", ""),
            "coil_id": coil_id,
            "confidence": round(confidence, 3),
            "status": status,
            "timestamp": time.time(),
            **kwargs,
        }
        msg = String()
        msg.data = json.dumps(result)
        self._result_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
