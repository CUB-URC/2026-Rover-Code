"""Stamp-preserving YOLO observations. The best box is for display only."""
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from cv_bridge import CvBridge

import cv2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

try:
    from ultralytics import YOLO
    ULTRALYTICS_AVAILABLE = True
except ImportError:
    ULTRALYTICS_AVAILABLE = False


class YoloNode(Node):
    """Observe camera frames with a configured local detector."""

    def __init__(self):
        super().__init__("yolo_node")

        # --- STATE ---
        self.model = None
        self.bridge = CvBridge()

        self._setup_parameters()
        self._setup_subscriptions()
        self._setup_publishers()
        try:
            self._load_model()
        except Exception as err:
            self.model = None
            self.get_logger().error(f"Unable to load detector: {err}")

        self.frame_count = 0

    def _setup_parameters(self):
        self.model_path = os.path.expanduser(self.declare_parameter("model_path", "").value)
        self.confidence_threshold = self.declare_parameter("confidence_threshold", 0.5).value
        self.class_names = self.declare_parameter(
            "class_names", ["hammer", "mallet", "bottle"]
        ).value
        self.process_every_n = self.declare_parameter("process_every_n", 3).value
        if type(self.process_every_n) is not int or self.process_every_n < 1:
            raise ValueError("process_every_n must be a positive integer")
        if (not 0.0 <= self.confidence_threshold <= 1.0 or not self.class_names
                or any(not x.strip() for x in self.class_names)
                or len(self.class_names) != len(set(self.class_names))):
            raise ValueError("Invalid confidence threshold or class list")

    def _load_model(self):
        if not ULTRALYTICS_AVAILABLE:
            self.get_logger().warn("ultralytics missing. YOLO inference disabled.")
            return

        if not self.model_path:
            self.get_logger().warn("no model_path set. YOLO inference disabled.")
            return

        if not os.path.exists(self.model_path):
            self.get_logger().warn(f"model missing: {self.model_path}")
            return

        self.model = YOLO(self.model_path)
        self.get_logger().info(f"YOLO model loaded from: {self.model_path}")

    def _setup_subscriptions(self):
        self.image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.subscription = self.create_subscription(
            Image, "/image", self.listener_callback, qos_profile=self.image_qos
        )

    def _setup_publishers(self):
        self.debug_pub = self.create_publisher(
            Image, "perception/yolo_debug", qos_profile=self.image_qos
        )
        self.detections_pub = self.create_publisher(
            Detection2DArray, "perception/detections", 1
        )
        self.best_detection_pub = self.create_publisher(
            Detection2D, "mission/object_detection", 1
        )
        self.status_pub = self.create_publisher(
            DiagnosticArray, "perception/yolo_status", 1
        )

    def _report(self, header, code, reason):
        msg = DiagnosticArray()
        msg.header = header
        status = DiagnosticStatus()
        status.name = "perception/yolo"
        status.level = code
        status.message = reason
        # Count attempted frames, including failed inference. Gaps expose lost
        # diagnostics separately from intentionally skipped input callbacks.
        status.values = [
            KeyValue(key="attempt", value=str(self.frame_count // self.process_every_n)),
            KeyValue(key="stride", value=str(self.process_every_n)),
        ]
        msg.status.append(status)
        self.status_pub.publish(msg)

    def listener_callback(self, msg):
        """Preserve the existing processing stride. A skipped frame has no result."""
        self.frame_count += 1
        if self.frame_count % self.process_every_n:
            return
        if self.model is None:
            self._report(msg.header, DiagnosticStatus.ERROR, "model_unavailable")
            return
        if not msg.header.frame_id or not msg.header.frame_id.strip():
            self._report(msg.header, DiagnosticStatus.ERROR, "missing_frame")
            return
        stamp = msg.header.stamp
        if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000 or not (stamp.sec or stamp.nanosec):
            self._report(msg.header, DiagnosticStatus.ERROR, "missing_stamp")
            return

        detections = Detection2DArray()
        detections.header = msg.header
        best = None
        best_score = -1.0
        debug_boxes = [] if self.debug_pub.get_subscription_count() else None
        try:
            image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            result = self.model(
                image, imgsz=640, conf=self.confidence_threshold, verbose=False
            )[0]
            height, width = image.shape[:2]
            # Transfer once per frame rather than synchronizing each box scalar.
            boxes = result.boxes
            if hasattr(boxes, "cpu"):
                boxes = boxes.cpu().numpy()
            for box in boxes:
                conf = float(box.conf[0])
                raw_class = float(box.cls[0])
                if not (0 <= conf <= 1 and raw_class.is_integer()
                        and 0 <= raw_class < len(self.class_names)):
                    raise ValueError("bad score or unmapped class")
                label = self.class_names[int(raw_class)]
                x1, y1, x2, y2 = map(float, box.xyxy[0])
                if not (label.strip() and 0 <= x1 < x2 <= width
                        and 0 <= y1 < y2 <= height):
                    raise ValueError("invalid label or image coordinates")
                det = Detection2D()
                det.header = msg.header
                det.bbox.center.position.x = (x1 + x2) / 2
                det.bbox.center.position.y = (y1 + y2) / 2
                det.bbox.size_x = x2 - x1
                det.bbox.size_y = y2 - y1
                pred = ObjectHypothesisWithPose()
                pred.hypothesis.class_id = label
                pred.hypothesis.score = conf
                det.results.append(pred)
                detections.detections.append(det)
                if conf > best_score:
                    best, best_score = det, conf
                if debug_boxes is not None:
                    debug_boxes.append((int(x1), int(y1), int(x2), int(y2), label, conf))
        except Exception as err:
            self._report(msg.header, DiagnosticStatus.ERROR, "invalid_result")
            self.get_logger().error(f"Detection failed: {err}", throttle_duration_sec=5.0)
            return

        # One authoritative publication attempt. An empty array means healthy inference.
        self.detections_pub.publish(detections)
        self._report(msg.header, DiagnosticStatus.OK, "processed")
        if best is not None:
            self.best_detection_pub.publish(best)
        if debug_boxes is None:
            return
        try:
            debug = image.copy()
            for x1, y1, x2, y2, label, conf in debug_boxes:
                cv2.rectangle(debug, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(debug, f"{label} {conf:.2f}", (x1, max(12, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            small = cv2.resize(debug, (0, 0), fx=0.5, fy=0.5)
            frame = self.bridge.cv2_to_imgmsg(small, "bgr8")
            frame.header = msg.header
            self.debug_pub.publish(frame)
        except Exception as err:
            self.get_logger().warn(f"Debug view failed: {err}", throttle_duration_sec=5.0)


def main(args=None):
    """Run the detector node."""
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
