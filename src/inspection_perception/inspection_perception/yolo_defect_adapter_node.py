#!/usr/bin/env python3
"""
YOLO 输电缺陷热插拔适配节点 (yolo_defect_adapter)。

功能说明：
1. 运行时懒加载 ~/ros2_ws 中的 yolo_msgs.msg.DetectionArray，避免 ~/powerline_uav_ws 在独立编译时强耦合外部消息包。
2. 订阅 yolo_ros 输出 (/yolo/detections_3d 或 /yolo/detections)，读取 YAML 类别映射表：
   - 命中映射表：将任意 YOLO 类别标签转换为标准电力缺陷名（bird_nest / foreign_object / insulator_defect）；
   - 未命中映射表且 passthrough_unmapped=True：保留原始 YOLO 标签透传，兼容 COCO 默认权重或自定义拓展类别。
3. 计算归一化中心偏心 (bbox_cx_norm, bbox_cy_norm)，并优先复用 yolo_ros 3D 框或回退深度图+相机内参+6级动态 TF2
   计算 odom 世界坐标系 3D 位置，最终统一发布到 /inspection/defects，实现算法层热插拔而业务层零修改。
"""

import math
import os
import sys
from typing import Dict, Optional, Tuple

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from inspection_interfaces.msg import DefectArray, DefectDetection
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
import tf2_geometry_msgs  # noqa: F401
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from inspection_perception.defect_detector_node import extract_median_depth


STANDARD_COLORS: Dict[str, Tuple[Tuple[int, int, int], Tuple[float, float, float]]] = {
    "foreign_object": ((40, 40, 255), (1.0, 0.15, 0.15)),
    "bird_nest": ((20, 150, 255), (0.95, 0.50, 0.10)),
    "insulator_defect": ((0, 235, 255), (1.0, 0.88, 0.10)),
}
DEFAULT_COLOR = ((255, 180, 40), (0.20, 0.72, 1.0))


def _load_class_mapping(mapping_file: str) -> Dict[str, str]:
    """从 YAML 文件读取大小写无关的 YOLO 标签 -> 标准缺陷类别映射表。"""
    if not mapping_file or not os.path.isfile(mapping_file):
        return {}
    with open(mapping_file, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    raw_map = data.get("class_mapping", data)
    if not isinstance(raw_map, dict):
        return {}

    cleaned: Dict[str, str] = {}
    for k, v in raw_map.items():
        if isinstance(k, str) and isinstance(v, str) and k.strip() and v.strip():
            cleaned[k.strip().lower()] = v.strip()
    return cleaned


class YoloDefectAdapterNode(Node):
    """yolo_ros 输出到统一电力缺陷契约 (/inspection/defects) 的热插拔适配器。"""

    def __init__(self, detection_array_cls) -> None:
        super().__init__("yolo_defect_adapter")

        self.declare_parameter("yolo_detections_topic", "/yolo/detections_3d")
        self.declare_parameter("rgb_topic", "/camera/rgb/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/rgb/camera_info")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("optical_frame", "camera_optical_frame")
        self.declare_parameter("mapping_file", "")
        self.declare_parameter("passthrough_unmapped", True)
        self.declare_parameter("min_confidence", 0.25)
        self.declare_parameter("deadband_norm", 0.05)

        self.mapping_file = str(self.get_parameter("mapping_file").value).strip()
        self.class_mapping = _load_class_mapping(self.mapping_file)
        self.passthrough_unmapped = bool(self.get_parameter("passthrough_unmapped").value)
        self.min_confidence = float(self.get_parameter("min_confidence").value)
        self.deadband_norm = float(self.get_parameter("deadband_norm").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.optical_frame = str(self.get_parameter("optical_frame").value)

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.latest_rgb: Optional[np.ndarray] = None
        self.latest_depth: Optional[np.ndarray] = None
        self.latest_info: Optional[CameraInfo] = None
        self.latest_clearance: Optional[float] = None
        self.img_width: int = 640
        self.img_height: int = 480

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        yolo_topic = str(self.get_parameter("yolo_detections_topic").value)
        self.create_subscription(detection_array_cls, yolo_topic, self._on_yolo_detections, 10)
        self.create_subscription(Image, str(self.get_parameter("rgb_topic").value), self._on_rgb, sensor_qos)
        self.create_subscription(Image, str(self.get_parameter("depth_topic").value), self._on_depth, sensor_qos)
        self.create_subscription(CameraInfo, str(self.get_parameter("camera_info_topic").value), self._on_info, sensor_qos)
        self.create_subscription(Float32, "/safety/clearance", self._on_clearance, 10)

        self.defects_pub = self.create_publisher(DefectArray, "/inspection/defects", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/inspection/defect_markers", 10)
        self.debug_pub = self.create_publisher(Image, "/inspection/debug_image", 5)

        self.get_logger().info(
            f"yolo_defect_adapter 已启动：订阅 {yolo_topic} -> /inspection/defects，"
            f"已加载映射条数={len(self.class_mapping)}，未命中透传={self.passthrough_unmapped}"
        )

    def _on_rgb(self, msg: Image) -> None:
        self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        self.img_height, self.img_width = self.latest_rgb.shape[:2]

    def _on_depth(self, msg: Image) -> None:
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

    def _on_info(self, msg: CameraInfo) -> None:
        self.latest_info = msg
        if msg.width > 0 and msg.height > 0:
            self.img_width = int(msg.width)
            self.img_height = int(msg.height)

    def _on_clearance(self, msg: Float32) -> None:
        self.latest_clearance = float(msg.data)

    def _map_defect_type(self, raw_name: str) -> Optional[str]:
        key = raw_name.strip().lower()
        if key in self.class_mapping:
            return self.class_mapping[key]
        if self.passthrough_unmapped and raw_name.strip():
            return raw_name.strip()
        return None

    def _resolve_3d_point(self, yolo_det, u: int, v: int) -> Optional[Tuple[float, float, float, float]]:
        """
        获取缺陷在 odom 系下的 3D 坐标与传感器直线距离 (x, y, z, dist)。

        优先级：
        1. yolo_ros 自带 bbox3d（已含有效坐标与 frame_id）；
        2. 结合本机最新深度图 5x5 中值 + 相机内参 + TF2 变换到 odom。
        """
        bbox3d = getattr(yolo_det, "bbox3d", None)
        if bbox3d is not None and getattr(bbox3d, "frame_id", ""):
            pos = bbox3d.center.position
            norm_sq = pos.x * pos.x + pos.y * pos.y + pos.z * pos.z
            if math.isfinite(norm_sq) and norm_sq > 1e-4:
                src_frame = bbox3d.frame_id
                if src_frame == self.odom_frame:
                    dist_m = self._estimate_camera_distance(pos.x, pos.y, pos.z)
                    return (float(pos.x), float(pos.y), float(pos.z), dist_m)
                pt_src = PointStamped()
                pt_src.header.frame_id = src_frame
                pt_src.header.stamp = rclpy.time.Time().to_msg()
                pt_src.point.x = float(pos.x)
                pt_src.point.y = float(pos.y)
                pt_src.point.z = float(pos.z)
                try:
                    pt_odom = self.tf_buffer.transform(pt_src, self.odom_frame)
                    dist_m = self._estimate_camera_distance(
                        pt_odom.point.x, pt_odom.point.y, pt_odom.point.z
                    )
                    return (
                        float(pt_odom.point.x),
                        float(pt_odom.point.y),
                        float(pt_odom.point.z),
                        dist_m,
                    )
                except TransformException:
                    pass

        if self.latest_depth is not None and self.latest_info is not None:
            depth_z = extract_median_depth(self.latest_depth, u, v)
            if depth_z is not None:
                fx = float(self.latest_info.k[0])
                fy = float(self.latest_info.k[4])
                cx_k = float(self.latest_info.k[2])
                cy_k = float(self.latest_info.k[5])
                if fx > 1.0 and fy > 1.0:
                    xc = (u - cx_k) * depth_z / fx
                    yc = (v - cy_k) * depth_z / fy
                    zc = depth_z
                    pt_opt = PointStamped()
                    pt_opt.header.frame_id = self.optical_frame
                    pt_opt.header.stamp = rclpy.time.Time().to_msg()
                    pt_opt.point.x = float(xc)
                    pt_opt.point.y = float(yc)
                    pt_opt.point.z = float(zc)
                    try:
                        pt_odom = self.tf_buffer.transform(pt_opt, self.odom_frame)
                        dist_m = math.sqrt(xc * xc + yc * yc + zc * zc)
                        return (
                            float(pt_odom.point.x),
                            float(pt_odom.point.y),
                            float(pt_odom.point.z),
                            float(dist_m),
                        )
                    except TransformException:
                        pass

        return None

    def _estimate_camera_distance(self, ox: float, oy: float, oz: float) -> float:
        """计算目标在 odom 下到当前相机光学原点的欧氏距离。"""
        try:
            tf_cam = self.tf_buffer.lookup_transform(
                self.odom_frame, self.optical_frame, rclpy.time.Time()
            )
            tx = tf_cam.transform.translation.x
            ty = tf_cam.transform.translation.y
            tz = tf_cam.transform.translation.z
            return float(math.sqrt((ox - tx) ** 2 + (oy - ty) ** 2 + (oz - tz) ** 2))
        except TransformException:
            return float(math.sqrt(ox * ox + oy * oy + oz * oz))

    def _on_yolo_detections(self, msg) -> None:
        defect_arr = DefectArray()
        defect_arr.header.stamp = msg.header.stamp
        defect_arr.header.frame_id = self.odom_frame

        marker_arr = MarkerArray()
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        marker_arr.markers.append(clear_m)

        w = max(2, self.img_width)
        h = max(2, self.img_height)
        cx_img = w / 2.0
        cy_img = h / 2.0

        canvas = self.latest_rgb.copy() if self.latest_rgb is not None else None
        if canvas is not None:
            icx, icy = int(cx_img), int(cy_img)
            db_w = int(self.deadband_norm * w * 0.5)
            db_h = int(self.deadband_norm * h * 0.5)
            cv2.line(canvas, (icx - 18, icy), (icx + 18, icy), (0, 220, 0), 1)
            cv2.line(canvas, (icx, icy - 18), (icx, icy + 18), (0, 220, 0), 1)
            cv2.rectangle(canvas, (icx - db_w, icy - db_h), (icx + db_w, icy + db_h), (0, 200, 0), 1)

        marker_id = 1
        any_locked = False

        for y_det in msg.detections:
            score = float(y_det.score)
            if score < self.min_confidence:
                continue

            mapped_type = self._map_defect_type(str(y_det.class_name))
            if mapped_type is None:
                continue

            u_float = float(y_det.bbox.center.position.x)
            v_float = float(y_det.bbox.center.position.y)
            bw = max(4.0, float(y_det.bbox.size.x))
            bh = max(4.0, float(y_det.bbox.size.y))
            u = int(max(0, min(w - 1, round(u_float))))
            v = int(max(0, min(h - 1, round(v_float))))

            cx_norm = (u_float - cx_img) / cx_img
            cy_norm = (v_float - cy_img) / cy_img

            det = DefectDetection()
            det.header.stamp = msg.header.stamp
            det.header.frame_id = self.odom_frame
            det.detector_source = "yolo_ros"
            det.defect_type = mapped_type
            det.confidence = score
            det.has_3d = False
            det.distance_m = 0.0
            det.bbox_cx_norm = float(max(-1.0, min(1.0, cx_norm)))
            det.bbox_cy_norm = float(max(-1.0, min(1.0, cy_norm)))

            if abs(det.bbox_cx_norm) <= self.deadband_norm and abs(det.bbox_cy_norm) <= self.deadband_norm:
                any_locked = True

            bgr_col, rgb_col = STANDARD_COLORS.get(mapped_type, DEFAULT_COLOR)
            label = f"{mapped_type} {score:.2f}"

            pt_3d = self._resolve_3d_point(y_det, u, v)
            if pt_3d is not None:
                ox, oy, oz, dist_m = pt_3d
                det.has_3d = True
                det.position_in_odom.x = ox
                det.position_in_odom.y = oy
                det.position_in_odom.z = oz
                det.distance_m = float(dist_m)
                label = f"{mapped_type} {dist_m:.2f}m ({score:.2f})"

                sp = Marker()
                sp.header.frame_id = self.odom_frame
                sp.header.stamp = self.get_clock().now().to_msg()
                sp.ns = "powerline_defects"
                sp.id = marker_id
                marker_id += 1
                sp.type = Marker.SPHERE
                sp.action = Marker.ADD
                sp.pose.position = det.position_in_odom
                sp.pose.orientation.w = 1.0
                sp.scale.x = 0.42
                sp.scale.y = 0.42
                sp.scale.z = 0.42
                sp.color.r, sp.color.g, sp.color.b = rgb_col
                sp.color.a = 0.92
                marker_arr.markers.append(sp)

                tx_m = Marker()
                tx_m.header = sp.header
                tx_m.ns = "powerline_defects"
                tx_m.id = marker_id
                marker_id += 1
                tx_m.type = Marker.TEXT_VIEW_FACING
                tx_m.action = Marker.ADD
                tx_m.pose.position.x = ox
                tx_m.pose.position.y = oy
                tx_m.pose.position.z = oz + 0.45
                tx_m.pose.orientation.w = 1.0
                tx_m.scale.z = 0.24
                tx_m.color.r, tx_m.color.g, tx_m.color.b = rgb_col
                tx_m.color.a = 1.0
                tx_m.text = f"{mapped_type} ({dist_m:.2f}m)"
                marker_arr.markers.append(tx_m)

            defect_arr.defects.append(det)

            if canvas is not None:
                x0 = int(max(0, round(u_float - bw * 0.5)))
                y0 = int(max(0, round(v_float - bh * 0.5)))
                x1 = int(min(w - 1, round(u_float + bw * 0.5)))
                y1 = int(min(h - 1, round(v_float + bh * 0.5)))
                cv2.rectangle(canvas, (x0, y0), (x1, y1), bgr_col, 2)
                cv2.circle(canvas, (u, v), 4, (0, 255, 255), -1)
                cv2.putText(
                    canvas,
                    label,
                    (max(6, x0), max(22, y0 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    bgr_col,
                    2,
                    cv2.LINE_AA,
                )

        self.defects_pub.publish(defect_arr)
        self.marker_pub.publish(marker_arr)

        if canvas is not None:
            servo_text = (
                "YOLO IBVS: LOCKED" if any_locked else (
                    "YOLO IBVS: TRACKING" if defect_arr.defects else "YOLO ADAPTER: IDLE"
                )
            )
            servo_col = (0, 255, 100) if any_locked else (0, 220, 255)
            clr_text = (
                f"Clearance: {self.latest_clearance:.2f} m"
                if self.latest_clearance is not None
                else "Clearance: -- m"
            )
            cv2.putText(canvas, servo_text, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.68, servo_col, 2, cv2.LINE_AA)
            cv2.putText(canvas, clr_text, (14, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (235, 235, 235), 2, cv2.LINE_AA)

            out_msg = self.bridge.cv2_to_imgmsg(canvas, encoding="bgr8")
            out_msg.header = msg.header
            self.debug_pub.publish(out_msg)


def main(args=None) -> None:
    try:
        from yolo_msgs.msg import DetectionArray
    except ImportError as exc:
        print(
            "[错误] 未检测到 yolo_msgs，请先在当前终端执行：\n"
            "  source /opt/ros/jazzy/setup.bash\n"
            "  source ~/ros2_ws/install/setup.bash\n"
            "  source ~/powerline_uav_ws/install/setup.bash\n"
            f"详细错误：{exc}",
            file=sys.stderr,
        )
        sys.exit(1)

    rclpy.init(args=args)
    node = YoloDefectAdapterNode(DetectionArray)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
