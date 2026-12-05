"""Headless victim detector on the Writer's Raspberry Pi (YOLO person detection, no display).

Reads the Pi Camera (CSI, through libcamera + GStreamer) or a USB webcam with OpenCV, runs an Ultralytics YOLO person model
(a ``*-pose`` model; on a Pi 4 use ``yolov8n-pose`` exported to NCNN,
``yolo export model=yolov8n-pose.pt format=ncnn imgsz=320`` -> model: yolov8n-pose_ncnn_model),
applies a "3 of the last 5 frames" confirmation, and publishes for the best
person box:

  /writer/victims  String JSON {"bearing_rad", "range_guess_m", "confidence", "posture", "box"}

event_fusion turns the bearing into a map position with the LiDAR. Optional debug
image: /writer/victim_camera/annotated (sensor_msgs/CompressedImage) when publish_debug.
"""
from __future__ import annotations

import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from .events import FrameVote, camera_bearing, posture_from_box, range_from_box


class VictimCamera(Node):
    def __init__(self) -> None:
        super().__init__("victim_camera")
        self.declare_parameter("robot_id", "writer")
        # "0" = USB webcam, "libcamera" = Pi Camera Module (CSI ribbon) through GStreamer,
        # or a video file path for rehearsal.
        self.declare_parameter("source", "libcamera")
        self.declare_parameter("model", "yolov8n-pose.pt")    # copy the .pt next to the workspace beforehand
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("hfov_deg", 62.2)              # Pi Camera v2; ~70 for most USB webcams
        self.declare_parameter("vfov_deg", 48.8)
        self.declare_parameter("camera_yaw_deg", 0.0)         # camera mounting angle vs base_link x
        self.declare_parameter("conf", 0.45)
        self.declare_parameter("imgsz", 320)
        self.declare_parameter("confirm_needed", 3)
        self.declare_parameter("confirm_window", 5)
        self.declare_parameter("period_s", 0.2)
        self.declare_parameter("publish_debug", False)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        ns = f"/{p('robot_id')}"
        self.pub = self.create_publisher(String, f"{ns}/victims", 10)
        self.debug_pub = self.create_publisher(CompressedImage, f"{ns}/victim_camera/annotated", 1)
        self.vote = FrameVote(int(p("confirm_needed")), int(p("confirm_window")))
        self.frame = None
        self.lock = threading.Lock()
        try:
            import cv2  # noqa: PLC0415
            from ultralytics import YOLO  # noqa: PLC0415
        except ImportError as exc:
            self.get_logger().error(f"victim camera disabled: {exc} (pip install ultralytics opencv-python-headless)")
            self.cv2 = None
            return
        self.cv2 = cv2
        self.model = YOLO(str(p("model")))
        src = str(p("source"))
        if src == "libcamera":
            # Needs OpenCV built with GStreamer (apt python3-opencv, not the pip wheel) and the
            # libcamera GStreamer element (apt gstreamer1.0-libcamera).
            pipeline = (f"libcamerasrc ! video/x-raw,width={int(p('width'))},height={int(p('height'))},"
                        "framerate=15/1 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1")
            self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        else:
            self.cap = cv2.VideoCapture(int(src) if src.isdigit() else src)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(p("width")))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(p("height")))
        if not self.cap.isOpened():
            self.get_logger().error(f"camera {src} cannot be opened: no victim detection")
            return
        threading.Thread(target=self._reader, daemon=True).start()
        self.create_timer(float(p("period_s")), self.step)
        self.get_logger().info(f"victim camera on {src} with {p('model')}")

    def _reader(self) -> None:
        # Always keep only the newest frame : no growing latency.
        while rclpy.ok():
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self.lock:
                self.frame = frame

    def step(self) -> None:
        with self.lock:
            frame, self.frame = self.frame, None
        if frame is None:
            return
        h, w = frame.shape[:2]
        result = self.model(frame, classes=[0], conf=float(self.p("conf")), imgsz=int(self.p("imgsz")), verbose=False)[0]
        best = None
        for box in result.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
            conf = float(box.conf[0])
            if best is None or conf > best[4]:
                best = (x1, y1, x2, y2, conf)
        confirmed = self.vote.update(best is not None)
        if best is not None and confirmed:
            x1, y1, x2, y2, conf = best
            bearing = camera_bearing((x1 + x2) / 2.0, w, math.radians(float(self.p("hfov_deg"))))
            bearing += math.radians(float(self.p("camera_yaw_deg")))
            self.pub.publish(String(data=json.dumps({
                "bearing_rad": round(bearing, 4),
                "range_guess_m": round(range_from_box(y2 - y1, h, math.radians(float(self.p("vfov_deg")))), 2),
                "confidence": round(conf, 3),
                "posture": posture_from_box(x2 - x1, y2 - y1),
                "box": [round(x1), round(y1), round(x2), round(y2)],
            })))
        if bool(self.p("publish_debug")):
            img = result.plot()
            ok, enc = self.cv2.imencode(".jpg", img, [self.cv2.IMWRITE_JPEG_QUALITY, 60])
            if ok:
                msg = CompressedImage(format="jpeg", data=enc.tobytes())
                msg.header.stamp = self.get_clock().now().to_msg()
                self.debug_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = VictimCamera()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
