#!/usr/bin/env python3
"""ROS 2 YOLOv8 Object Detection Node for the Lynx M20 front RGB camera."""

import glob
import subprocess
import time
import cv2
import torch
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge
from ultralytics import YOLO


def read_cpu_times():
    """Read total and idle CPU jiffies from /proc/stat."""
    with open('/proc/stat', 'r') as f:
        parts = f.readline().split()
    vals = [int(x) for x in parts[1:8]]
    idle = vals[3] + vals[4]
    total = sum(vals)
    return idle, total


def read_gpu_percent():
    """Read GPU utilization % from AMD sysfs (V2000) or nvidia-smi (NVIDIA)."""
    for path in sorted(glob.glob('/sys/class/drm/card*/device/gpu_busy_percent')):
        try:
            with open(path, 'r') as f:
                return f'{float(f.read().strip()):.1f}%'
        except Exception:
            pass
    try:
        out = subprocess.check_output(
            ['nvidia-smi', '--query-gpu=utilization.gpu', '--format=csv,noheader,nounits'],
            stderr=subprocess.DEVNULL, timeout=0.5
        ).decode().strip()
        if out:
            return f'{float(out.splitlines()[0]):.1f}%'
    except Exception:
        pass
    return 'N/A'


def select_safe_device(requested: str) -> str:
    """Select inference device, avoiding unsupported older CUDA architectures."""
    if requested and requested != 'auto':
        return requested
    if torch.cuda.is_available():
        major, minor = torch.cuda.get_device_capability(0)
        # PyTorch cu130 binaries in this environment require sm_75+
        if (major, minor) >= (7, 5):
            return 'cuda:0'
    return 'cpu'


class YoloDetectorNode(Node):
    def __init__(self):
        super().__init__('yolo_detector_node')

        self.declare_parameter('model_path', 'yolov8n.pt')
        self.declare_parameter('conf_threshold', 0.30)
        self.declare_parameter('imgsz', 416)
        self.declare_parameter('max_fps', 5.0)
        self.declare_parameter('device', 'auto')
        self.declare_parameter('image_topic', '/m20/camera/image_raw')

        model_path = self.get_parameter('model_path').value
        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.min_period = 1.0 / max(float(self.get_parameter('max_fps').value), 0.5)
        requested_device = str(self.get_parameter('device').value)
        image_topic = str(self.get_parameter('image_topic').value)

        self.device = select_safe_device(requested_device)
        self.get_logger().info(f'Loading YOLO model "{model_path}" on device="{self.device}"...')
        self.model = YOLO(model_path)
        self.bridge = CvBridge()

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.image_sub = self.create_subscription(
            Image, image_topic, self.image_callback, sensor_qos
        )
        self.det_pub = self.create_publisher(Detection2DArray, '/m20/yolo/detections', 10)
        self.annot_pub = self.create_publisher(Image, '/m20/yolo/image_annotated', 10)

        self._last_time = time.monotonic()
        self._last_stat_time = time.monotonic()
        self._last_log_time = time.monotonic()
        self._prev_idle, self._prev_total = read_cpu_times()
        self._cpu_pct = 0.0
        self._gpu_str = read_gpu_percent()

        self.get_logger().info(
            f'YOLOv8 detector ready: subscribing to {image_topic}, '
            f'publishing /m20/yolo/detections and /m20/yolo/image_annotated'
        )

    def _update_resource_stats(self, now: float):
        if (now - self._last_stat_time) >= 1.0:
            idle, total = read_cpu_times()
            d_idle = idle - self._prev_idle
            d_total = total - self._prev_total
            if d_total > 0:
                self._cpu_pct = 100.0 * (1.0 - (d_idle / d_total))
            self._prev_idle, self._prev_total = idle, total
            self._gpu_str = read_gpu_percent()
            self._last_stat_time = now
        if (now - self._last_log_time) >= 2.0:
            self.get_logger().info(
                f'System Usage -> CPU: {self._cpu_pct:.1f}% | GPU: {self._gpu_str}'
            )
            self._last_log_time = now

    def image_callback(self, msg: Image):
        now = time.monotonic()
        if (now - self._last_time) < self.min_period:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warn(f'cv_bridge conversion failed: {exc}')
            return

        results = self.model(
            frame,
            conf=self.conf_threshold,
            imgsz=self.imgsz,
            device=self.device,
            verbose=False,
        )

        det_array = Detection2DArray()
        det_array.header = msg.header

        annotated = frame.copy()
        names = self.model.names

        if results and results[0].boxes is not None:
            boxes = results[0].boxes
            xyxy_list = boxes.xyxy.cpu().numpy()
            conf_list = boxes.conf.cpu().numpy()
            cls_list = boxes.cls.cpu().numpy().astype(int)

            for (x1, y1, x2, y2), conf, cls_id in zip(xyxy_list, conf_list, cls_list):
                label = names.get(int(cls_id), str(cls_id))
                cx = float((x1 + x2) * 0.5)
                cy = float((y1 + y2) * 0.5)
                w = float(x2 - x1)
                h = float(y2 - y1)

                det = Detection2D()
                det.header = msg.header
                det.bbox.center.position.x = cx
                det.bbox.center.position.y = cy
                det.bbox.size_x = w
                det.bbox.size_y = h

                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = label
                hyp.hypothesis.score = float(conf)
                det.results.append(hyp)
                det_array.detections.append(det)

                # Draw bounding box and label
                p1, p2 = (int(x1), int(y1)), (int(x2), int(y2))
                cv2.rectangle(annotated, p1, p2, (0, 220, 0), 2)
                text = f'{label} {conf:.2f}'
                (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
                ty = max(int(y1) - 6, th + 4)
                cv2.rectangle(annotated, (int(x1), ty - th - 4), (int(x1) + tw + 4, ty + 2), (0, 220, 0), -1)
                cv2.putText(
                    annotated, text, (int(x1) + 2, ty - 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2
                )

        now = time.monotonic()
        dt = max(now - self._last_time, 1e-6)
        self._last_time = now
        fps = 1.0 / dt
        self._update_resource_stats(now)
        cv2.putText(
            annotated,
            f'YOLOv8 ({self.device}) | {fps:.1f} FPS | dets: {len(det_array.detections)}',
            (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2
        )
        cv2.putText(
            annotated,
            f'CPU: {self._cpu_pct:.1f}% | GPU: {self._gpu_str}',
            (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2
        )

        self.det_pub.publish(det_array)
        annot_msg = Image()
        annot_msg.header = msg.header
        annot_msg.height = annotated.shape[0]
        annot_msg.width = annotated.shape[1]
        annot_msg.encoding = 'bgr8'
        annot_msg.is_bigendian = False
        annot_msg.step = annotated.shape[1] * 3
        annot_msg.data = annotated.tobytes()
        self.annot_pub.publish(annot_msg)


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
