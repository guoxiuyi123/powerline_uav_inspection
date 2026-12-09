#!/usr/bin/env python3
"""
输电线路 3 类缺陷 RGB-D 2D+3D 检测节点 (powerline_defect_detector)。

功能说明：
1. 订阅 /camera/rgb/image_raw、/camera/depth/image_raw 与 /camera/rgb/camera_info。
2. 使用 HSV 多区间分割同时检出 3 类模拟电力缺陷：
   - foreign_object  （导线红色飘挂异物）
   - bird_nest       （铁塔横担橙棕色鸟巢）
   - insulator_defect（绝缘子黄色破损异常环）
3. 结合深度图 5x5 邻域中值与相机内参反投影到 camera_optical_frame，
   并通过 6 级动态云台 TF2 变换到 odom 世界坐标系。
4. 发布 /inspection/defects、/inspection/defect_markers 与带十字准星和净空 HUD 的 /inspection/debug_image。
"""

import math
from typing import Dict, List, Optional, Tuple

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


# 3 类电力缺陷的颜色定义：((HSV 下界, HSV 上界)列表, BGR 画框颜色, RViz RGB 颜色)
DEFECT_SPECS: Dict[str, Tuple[List[Tuple[Tuple[int, int, int], Tuple[int, int, int]]], Tuple[int, int, int], Tuple[float, float, float]]] = {
    "foreign_object": (
        [((0, 130, 80), (8, 255, 255)), ((170, 130, 80), (180, 255, 255))],
        (40, 40, 255),
        (1.0, 0.15, 0.15),
    ),
    "bird_nest": (
        [((9, 110, 75), (22, 255, 255))],
        (20, 150, 255),
        (0.95, 0.50, 0.10),
    ),
    "insulator_defect": (
        [((23, 120, 90), (38, 255, 255))],
        (0, 235, 255),
        (1.0, 0.88, 0.10),
    ),
}


def extract_median_depth(depth_img: np.ndarray, u: int, v: int, half_win: int = 2) -> Optional[float]:
    """读取像素 (u, v) 周边窗口内的有效中值深度（米）。"""
    h, w = depth_img.shape[:2]
    x0 = max(0, u - half_win)
    x1 = min(w, u + half_win + 1)
    y0 = max(0, v - half_win)
    y1 = min(h, v + half_win + 1)

    patch = depth_img[y0:y1, x0:x1].astype(np.float32)
    if depth_img.dtype == np.uint16:
        patch = patch / 1000.0

    valid = patch[np.isfinite(patch) & (patch > 0.2) & (patch < 24.5)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


class PowerlineDefectDetectorNode(Node):
    """多类别输电缺陷 RGB-D 3D 检测与 HUD 发布节点。"""

    def __init__(self) -> None:
        super().__init__("powerline_defect_detector")

        self.declare_parameter("rgb_topic", "/camera/rgb/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/rgb/camera_info")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("optical_frame", "camera_optical_frame")
        self.declare_parameter("min_area_px", 150)
        self.declare_parameter("deadband_norm", 0.05)

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.latest_depth: Optional[np.ndarray] = None
        self.latest_info: Optional[CameraInfo] = None
        self.latest_clearance: Optional[float] = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            Image, str(self.get_parameter("rgb_topic").value), self._on_rgb, sensor_qos
        )
        self.create_subscription(
            Image, str(self.get_parameter("depth_topic").value), self._on_depth, sensor_qos
        )
        self.create_subscription(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), self._on_info, sensor_qos
        )
        self.create_subscription(
            Float32, "/safety/clearance", self._on_clearance, 10
        )

        self.defects_pub = self.create_publisher(DefectArray, "/inspection/defects", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/inspection/defect_markers", 10)
        self.debug_pub = self.create_publisher(Image, "/inspection/debug_image", 5)

        self.get_logger().info(
            "powerline_defect_detector 已启动：正在识别 bird_nest / foreign_object / insulator_defect。"
        )

    def _on_depth(self, msg: Image) -> None:
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

    def _on_info(self, msg: CameraInfo) -> None:
        self.latest_info = msg

    def _on_clearance(self, msg: Float32) -> None:
        self.latest_clearance = float(msg.data)

    def _on_rgb(self, msg: Image) -> None:
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        min_area = int(self.get_parameter("min_area_px").value)
        deadband = float(self.get_parameter("deadband_norm").value)
        odom_frame = str(self.get_parameter("odom_frame").value)
        optical_frame = str(self.get_parameter("optical_frame").value)

        defect_arr = DefectArray()
        defect_arr.header = msg.header
        marker_arr = MarkerArray()

        # 先清空上一帧标记，避免目标离开视野后残留旧框
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        marker_arr.markers.append(clear_m)

        # 绘制中心十字准星与 IBVS ±5% 锁定死区框
        cx_img, cy_img = w // 2, h // 2
        db_w, db_h = int(deadband * w * 0.5), int(deadband * h * 0.5)
        cv2.line(frame, (cx_img - 18, cy_img), (cx_img + 18, cy_img), (0, 220, 0), 1)
        cv2.line(frame, (cx_img, cy_img - 18), (cx_img, cy_img + 18), (0, 220, 0), 1)
        cv2.rectangle(
            frame,
            (cx_img - db_w, cy_img - db_h),
            (cx_img + db_w, cy_img + db_h),
            (0, 200, 0),
            1,
        )

        marker_id = 1
        any_locked = False

        for defect_type, (ranges, bgr_col, rgb_col) in DEFECT_SPECS.items():
            mask = np.zeros((h, w), dtype=np.uint8)
            for low, high in ranges:
                part = cv2.inRange(hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
                mask = cv2.bitwise_or(mask, part)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue

            largest = max(contours, key=cv2.contourArea)
            area = float(cv2.contourArea(largest))
            if area < min_area:
                continue

            x, y, bw, bh = cv2.boundingRect(largest)
            u = x + bw // 2
            v = y + bh // 2
            cx_norm = (u - cx_img) / float(max(1, cx_img))
            cy_norm = (v - cy_img) / float(max(1, cy_img))

            det = DefectDetection()
            det.header.stamp = msg.header.stamp
            det.header.frame_id = odom_frame
            det.detector_source = "opencv"
            det.defect_type = defect_type
            det.confidence = float(min(0.99, 0.70 + area / 15000.0))
            det.has_3d = False
            det.bbox_cx_norm = float(cx_norm)
            det.bbox_cy_norm = float(cy_norm)

            if abs(cx_norm) <= deadband and abs(cy_norm) <= deadband:
                any_locked = True

            label = f"{defect_type}"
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
                        pt_opt.header.frame_id = optical_frame
                        pt_opt.header.stamp = rclpy.time.Time().to_msg()
                        pt_opt.point.x = float(xc)
                        pt_opt.point.y = float(yc)
                        pt_opt.point.z = float(zc)

                        try:
                            pt_odom = self.tf_buffer.transform(pt_opt, odom_frame)
                            dist_3d = math.sqrt(xc * xc + yc * yc + zc * zc)
                            det.has_3d = True
                            det.position_in_odom = pt_odom.point
                            det.distance_m = float(dist_3d)
                            label = f"{defect_type} {dist_3d:.2f}m"

                            # 生成 RViz2 3D Marker
                            sp = Marker()
                            sp.header.frame_id = odom_frame
                            sp.header.stamp = self.get_clock().now().to_msg()
                            sp.ns = "powerline_defects"
                            sp.id = marker_id
                            marker_id += 1
                            sp.type = Marker.SPHERE
                            sp.action = Marker.ADD
                            sp.pose.position = pt_odom.point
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
                            tx_m.pose.position.x = pt_odom.point.x
                            tx_m.pose.position.y = pt_odom.point.y
                            tx_m.pose.position.z = pt_odom.point.z + 0.45
                            tx_m.pose.orientation.w = 1.0
                            tx_m.scale.z = 0.24
                            tx_m.color.r, tx_m.color.g, tx_m.color.b = rgb_col
                            tx_m.color.a = 1.0
                            tx_m.text = f"{defect_type} ({dist_3d:.2f}m)"
                            marker_arr.markers.append(tx_m)
                        except TransformException:
                            pass

            defect_arr.defects.append(det)

            cv2.rectangle(frame, (x, y), (x + bw, y + bh), bgr_col, 2)
            cv2.circle(frame, (u, v), 4, (0, 255, 255), -1)
            cv2.arrowedLine(frame, (cx_img, cy_img), (u, v), (255, 255, 0), 1, tipLength=0.15)
            cv2.putText(
                frame,
                label,
                (max(6, x), max(22, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                bgr_col,
                2,
                cv2.LINE_AA,
            )

        # 绘制顶部 HUD 状态栏：视觉伺服锁定状态 + 高压安全净空
        servo_text = "IBVS: LOCKED" if any_locked else (
            "IBVS: TRACKING" if defect_arr.defects else "IBVS: IDLE"
        )
        servo_col = (0, 255, 100) if any_locked else (0, 220, 255)
        clr_text = (
            f"Clearance: {self.latest_clearance:.2f} m"
            if self.latest_clearance is not None
            else "Clearance: -- m"
        )
        cv2.putText(frame, servo_text, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, servo_col, 2, cv2.LINE_AA)
        cv2.putText(frame, clr_text, (14, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (235, 235, 235), 2, cv2.LINE_AA)

        self.defects_pub.publish(defect_arr)
        self.marker_pub.publish(marker_arr)

        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        out_msg.header = msg.header
        self.debug_pub.publish(out_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PowerlineDefectDetectorNode()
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
