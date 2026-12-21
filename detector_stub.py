#!/usr/bin/env python3
"""Extensible perception stub.

This node demonstrates the detection pipeline interface without fabricating real AI results.
- By default auto_detection_enabled is FALSE.
- It subscribes to camera images and is structured so a YOLO/ML detector can be plugged in later.
- When enabled (for demo only), it performs simple OpenCV color/blob heuristics and emits
  clearly-labeled low-confidence 'unknown_object'/'rubble_detected' hints, NOT person confirmations.

Real person/casualty/under-rubble claims must come from validated models/sensors and human verification.
"""
import json
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np


class DetectorStub(Node):
    def __init__(self):
        super().__init__('resq_detector_stub')
        self.declare_parameter('auto_detection_enabled', False)
        self.declare_parameter('min_interval_sec', 10.0)
        self.enabled = bool(self.get_parameter('auto_detection_enabled').value)
        self.min_interval = float(self.get_parameter('min_interval_sec').value)
        self.bridge = CvBridge()
        self.last_emit = 0.0
        self.sub = self.create_subscription(Image, '/resq_drone/camera/image_raw', self.on_image, 10)
        self.pub = self.create_publisher(String, '/resq/events_in', 10)
        self.get_logger().info(f'Detector stub ready. auto_detection_enabled={self.enabled} (default False, no fabricated detections).')

    def on_image(self, msg: Image):
        if not self.enabled:
            return
        now = time.time()
        if (now - self.last_emit) < self.min_interval:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        # Simple heuristic demo only: detect large warm/orange-brown blobs as rubble/unknown hint.
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.array([5, 30, 30])
        upper = np.array([35, 180, 200])
        mask = cv2.inRange(hsv, lower, upper)
        ratio = float(np.count_nonzero(mask)) / float(mask.size)
        if ratio > 0.18:
            event = {
                'event_category': 'unknown_object',
                'confidence': min(0.45, round(ratio, 3)),
                'source': 'sensor_detection',
                'description': 'Heuristic visual anomaly detected (color/blob cue). Not a confirmed person/casualty. Requires operator review / ML model.',
                'force': False,
            }
            self.pub.publish(String(data=json.dumps(event)))
            self.last_emit = now
            self.get_logger().info(f'Emitted heuristic unknown_object hint ratio={ratio:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = DetectorStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
