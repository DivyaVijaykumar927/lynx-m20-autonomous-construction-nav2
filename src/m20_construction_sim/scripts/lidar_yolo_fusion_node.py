#!/usr/bin/env python3
"""Synchronized LiDAR + YOLOv8 Sensor Fusion Node for the Lynx M20.

Uses message_filters (ApproximateTimeSynchronizer), TF2, and CameraInfo intrinsics
to project 360-degree LiDAR points into camera_optical_frame, associate physical
distances with YOLO 2D bounding boxes, and publish:
  - /m20/fusion/obstacles (sensor_msgs/PointCloud2) for Nav2 costmaps
  - /m20/fusion/markers (visualization_msgs/MarkerArray) for RViz2
"""

import math
import struct
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import message_filters
import tf2_ros

from sensor_msgs.msg import LaserScan, CameraInfo, PointCloud2, PointField
from std_msgs.msg import Header
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_rot_matrix(q) -> np.ndarray:
    """Convert geometry_msgs/Quaternion to 3x3 rotation matrix."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def make_pointcloud2(points_xyz: np.ndarray, frame_id: str, stamp) -> PointCloud2:
    """Pack (N, 3) float32 array into sensor_msgs/PointCloud2."""
    msg = PointCloud2()
    msg.header = Header()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = int(points_xyz.shape[0])
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    if msg.width > 0:
        msg.data = points_xyz.astype(np.float32).tobytes()
    else:
        msg.data = b''
    return msg


class LidarYoloFusionNode(Node):
    def __init__(self):
        super().__init__('lidar_yolo_fusion_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('detections_topic', '/m20/yolo/detections')
        self.declare_parameter('camera_info_topic', '/m20/camera/camera_info')
        self.declare_parameter('target_frame', 'base_footprint')
        self.declare_parameter('sync_slop', 0.25)
        self.declare_parameter('bbox_margin_px', 8.0)

        scan_topic = str(self.get_parameter('scan_topic').value)
        det_topic = str(self.get_parameter('detections_topic').value)
        cinfo_topic = str(self.get_parameter('camera_info_topic').value)
        self.target_frame = str(self.get_parameter('target_frame').value)
        slop = float(self.get_parameter('sync_slop').value)
        self.bbox_margin = float(self.get_parameter('bbox_margin_px').value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.K = None
        self.img_width = 640
        self.img_height = 480

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.cinfo_sub = self.create_subscription(
            CameraInfo, cinfo_topic, self.camera_info_callback, sensor_qos
        )

        self.scan_sub = message_filters.Subscriber(self, LaserScan, scan_topic, qos_profile=sensor_qos)
        self.det_sub = message_filters.Subscriber(self, Detection2DArray, det_topic, qos_profile=10)

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.scan_sub, self.det_sub], queue_size=15, slop=slop
        )
        self.sync.registerCallback(self.fused_callback)

        self.pc_pub = self.create_publisher(PointCloud2, '/m20/fusion/obstacles', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/m20/fusion/markers', 10)

        self.get_logger().info(
            f'LiDAR-YOLO Fusion ready: syncing {scan_topic} + {det_topic} '
            f'-> /m20/fusion/obstacles & /m20/fusion/markers'
        )

    def camera_info_callback(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.img_width = msg.width
            self.img_height = msg.height
            self.get_logger().info(
                f'Camera intrinsics cached: {self.img_width}x{self.img_height}, '
                f'fx={self.K[0,0]:.1f}, fy={self.K[1,1]:.1f}'
            )

    def fused_callback(self, scan_msg: LaserScan, det_msg: Detection2DArray):
        if self.K is None:
            return

        cam_frame = det_msg.header.frame_id or 'camera_optical_frame'
        scan_frame = scan_msg.header.frame_id or 'lidar_link'

        # Lookup TF: scan_frame -> cam_frame, and cam_frame -> target_frame
        try:
            tf_scan_to_cam = self.tf_buffer.lookup_transform(
                cam_frame, scan_frame, rclpy.time.Time()
            )
            tf_cam_to_target = self.tf_buffer.lookup_transform(
                self.target_frame, cam_frame, rclpy.time.Time()
            )
        except Exception as exc:
            self.get_logger().debug(f'TF lookup pending: {exc}')
            return

        # Convert LaserScan polar -> 3D points in scan_frame
        ranges = np.asarray(scan_msg.ranges, dtype=np.float64)
        angles = scan_msg.angle_min + np.arange(len(ranges)) * scan_msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= scan_msg.range_min) & (ranges <= scan_msg.range_max)
        if not np.any(valid):
            self.pc_pub.publish(make_pointcloud2(np.empty((0, 3), dtype=np.float32), self.target_frame, scan_msg.header.stamp))
            return

        r_val = ranges[valid]
        a_val = angles[valid]
        pts_scan = np.column_stack((r_val * np.cos(a_val), r_val * np.sin(a_val), np.zeros_like(r_val)))

        # Transform scan points -> camera_optical_frame
        R_sc = quat_to_rot_matrix(tf_scan_to_cam.transform.rotation)
        t_sc = np.array([
            tf_scan_to_cam.transform.translation.x,
            tf_scan_to_cam.transform.translation.y,
            tf_scan_to_cam.transform.translation.z,
        ], dtype=np.float64)
        pts_cam = (R_sc @ pts_scan.T).T + t_sc

        # Keep points in front of camera
        front = pts_cam[:, 2] > 0.15
        pts_cam = pts_cam[front]
        if pts_cam.shape[0] == 0:
            self.pc_pub.publish(make_pointcloud2(np.empty((0, 3), dtype=np.float32), self.target_frame, scan_msg.header.stamp))
            return

        # Project 3D camera points -> 2D pixel coordinates
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]
        u = fx * (pts_cam[:, 0] / pts_cam[:, 2]) + cx
        v = fy * (pts_cam[:, 1] / pts_cam[:, 2]) + cy

        in_img = (u >= 0) & (u < self.img_width) & (v >= 0) & (v < self.img_height)
        pts_cam = pts_cam[in_img]
        u = u[in_img]
        v = v[in_img]

        R_ct = quat_to_rot_matrix(tf_cam_to_target.transform.rotation)
        t_ct = np.array([
            tf_cam_to_target.transform.translation.x,
            tf_cam_to_target.transform.translation.y,
            tf_cam_to_target.transform.translation.z,
        ], dtype=np.float64)

        fused_pts_target = []
        markers = MarkerArray()

        # Clear previous markers
        clear_m = Marker()
        clear_m.header.frame_id = self.target_frame
        clear_m.header.stamp = scan_msg.header.stamp
        clear_m.action = Marker.DELETEALL
        markers.markers.append(clear_m)

        for idx, det in enumerate(det_msg.detections):
            bx = det.bbox.center.position.x
            by = det.bbox.center.position.y
            bw = det.bbox.size_x
            bh = det.bbox.size_y
            u_min = bx - bw * 0.5 - self.bbox_margin
            u_max = bx + bw * 0.5 + self.bbox_margin
            v_min = by - bh * 0.5 - self.bbox_margin
            v_max = by + bh * 0.5 + self.bbox_margin

            in_box = (u >= u_min) & (u <= u_max) & (v >= v_min) & (v <= v_max)
            box_pts = pts_cam[in_box]
            if box_pts.shape[0] == 0:
                # 2D planar LiDAR fallback: match azimuth column [u_min, u_max]
                in_col = (u >= u_min) & (u <= u_max)
                box_pts = pts_cam[in_col]
            if box_pts.shape[0] == 0:
                continue

            # Use 25th percentile depth to reject background bleed-through at box edges
            depths = np.linalg.norm(box_pts, axis=1)
            dist_m = float(np.percentile(depths, 25))
            # Filter points near the foreground object depth
            fg_pts = box_pts[np.abs(depths - dist_m) < 0.6]
            if fg_pts.shape[0] == 0:
                fg_pts = box_pts

            centroid_cam = np.median(fg_pts, axis=0)
            centroid_target = (R_ct @ centroid_cam) + t_ct
            fg_target = (R_ct @ fg_pts.T).T + t_ct

            # Keep obstacle points within Nav2 costmap height band (0.05 .. 1.5 m)
            fg_target[:, 2] = np.clip(fg_target[:, 2], 0.10, 1.20)
            fused_pts_target.append(fg_target)

            label = det.results[0].hypothesis.class_id if det.results else 'object'
            score = det.results[0].hypothesis.score if det.results else 0.0

            # Sphere marker at fused 3D position
            m = Marker()
            m.header.frame_id = self.target_frame
            m.header.stamp = scan_msg.header.stamp
            m.ns = 'yolo_lidar_obstacles'
            m.id = idx * 2 + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(centroid_target[0])
            m.pose.position.y = float(centroid_target[1])
            m.pose.position.z = float(max(centroid_target[2], 0.35))
            m.pose.orientation.w = 1.0
            m.scale.x = 0.35
            m.scale.y = 0.35
            m.scale.z = 0.35
            m.color.r = 1.0
            m.color.g = 0.2
            m.color.b = 0.0
            m.color.a = 0.85
            markers.markers.append(m)

            # Text label marker with class + LiDAR distance
            tm = Marker()
            tm.header = m.header
            tm.ns = 'yolo_lidar_labels'
            tm.id = idx * 2 + 2
            tm.type = Marker.TEXT_VIEW_FACING
            tm.action = Marker.ADD
            tm.pose.position.x = float(centroid_target[0])
            tm.pose.position.y = float(centroid_target[1])
            tm.pose.position.z = float(max(centroid_target[2], 0.35)) + 0.45
            tm.pose.orientation.w = 1.0
            tm.scale.z = 0.25
            tm.color.r = 1.0
            tm.color.g = 1.0
            tm.color.b = 0.2
            tm.color.a = 1.0
            tm.text = f'{label} ({score:.2f}) {dist_m:.2f}m'
            markers.markers.append(tm)

        if fused_pts_target:
            all_pts = np.vstack(fused_pts_target)
        else:
            all_pts = np.empty((0, 3), dtype=np.float32)

        self.pc_pub.publish(make_pointcloud2(all_pts, self.target_frame, scan_msg.header.stamp))
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = LidarYoloFusionNode()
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
