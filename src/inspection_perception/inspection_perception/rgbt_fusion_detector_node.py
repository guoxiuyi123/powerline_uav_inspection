#!/usr/bin/env python3
"""
RGB + 红外热成像 (RGB-T) 双光融合电力电子故障检测节点 (rgbt_fusion_detector)。

功能说明：
1. 同步接收可见光 (/camera/rgb/image_raw)、物理摄氏温度场 (/camera/thermal/image_raw)、
   伪彩热图 (/camera/thermal/color_image) 与深度图 (/camera/depth/image_raw)。
2. 实现面向电力电子换流阀/变流站的“三模态互补跨谱融合检测”：
   - igbt_overheat      (thermal_only): 红外高温 >= 70°C 但可见光外观正常无焦灼/告警（直击纯 RGB 盲区）；
   - busbar_thermal_burn (rgbt_fusion) : 红外高温 >= 65°C 且与可见光橙黄烧蚀特征交叉验证（双光高置信确认）；
   - submodule_fault_led (rgb_only)    : 可见光醒目红色旁路故障灯但红外温度 < 60°C 正常（直击纯红外盲区）。
3. 复用 6 级动态云台 TF2 链将全部故障反投影到 odom 世界坐标系，统一发布到 /inspection/defects，
   并水平拼接输出 1280x480 左 RGB + 右红外伪彩双光并排诊断大屏 (/inspection/debug_image)。
"""

import math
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

from inspection_perception.defect_detector_node import extract_median_depth
from inspection_perception.thermal_camera_sim_node import render_thermal_color


FAULT_STYLES: Dict[str, Tuple[Tuple[int, int, int], Tuple[float, float, float]]] = {
    "igbt_overheat": ((230, 50, 240), (0.95, 0.20, 0.90)),
    "busbar_thermal_burn": ((20, 110, 255), (1.0, 0.40, 0.05)),
    "submodule_fault_led": ((35, 35, 255), (1.0, 0.12, 0.12)),
    "bess_pcs_overheat": ((230, 50, 240), (0.95, 0.20, 0.90)),
    "pcc_terminal_burn": ((20, 110, 255), (1.0, 0.40, 0.05)),
    "feeder_joint_overheat": ((230, 50, 240), (0.95, 0.20, 0.90)),
    "aidc_busbar_overheat": ((230, 50, 240), (0.95, 0.20, 0.90)),
    "aidc_fault_led": ((35, 35, 255), (1.0, 0.12, 0.12)),
}


class RgbtFusionDetectorNode(Node):
    """电力电子设备 RGB + Thermal 双光融合检测与并排 HUD 可视化节点。"""

    def __init__(self) -> None:
        super().__init__("rgbt_fusion_detector")

        self.declare_parameter("rgb_topic", "/camera/rgb/image_raw")
        self.declare_parameter("thermal_topic", "/camera/thermal/image_raw")
        self.declare_parameter("thermal_color_topic", "/camera/thermal/color_image")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/rgb/camera_info")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("optical_frame", "camera_optical_frame")
        self.declare_parameter("hotspot_thresh_c", 65.0)
        self.declare_parameter("igbt_only_thresh_c", 70.0)
        self.declare_parameter("min_area_px", 120)
        self.declare_parameter("deadband_norm", 0.05)
        self.declare_parameter("zone_semantic_rules_json", "[]")
        self.zone_rules = self._parse_zone_rules(str(self.get_parameter("zone_semantic_rules_json").value))

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.latest_thermal_c: Optional[np.ndarray] = None
        self.latest_thermal_color: Optional[np.ndarray] = None
        self.latest_depth: Optional[np.ndarray] = None
        self.latest_info: Optional[CameraInfo] = None
        self.latest_clearance: Optional[float] = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Image, str(self.get_parameter("rgb_topic").value), self._on_rgb, sensor_qos)
        self.create_subscription(Image, str(self.get_parameter("thermal_topic").value), self._on_thermal, sensor_qos)
        self.create_subscription(
            Image, str(self.get_parameter("thermal_color_topic").value), self._on_thermal_color, sensor_qos
        )
        self.create_subscription(Image, str(self.get_parameter("depth_topic").value), self._on_depth, sensor_qos)
        self.create_subscription(CameraInfo, str(self.get_parameter("camera_info_topic").value), self._on_info, sensor_qos)
        self.create_subscription(Float32, "/safety/clearance", self._on_clearance, 10)

        self.defects_pub = self.create_publisher(DefectArray, "/inspection/defects", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/inspection/defect_markers", 10)
        self.debug_pub = self.create_publisher(Image, "/inspection/debug_image", 5)

        self.get_logger().info(
            "rgbt_fusion_detector 已启动：正在融合 RGB + 红外温度场检测 IGBT 过热 / 母排烧蚀 / 旁路红灯。"
        )

    @staticmethod
    def _parse_zone_rules(raw_json: str):
        import json as _json
        try:
            data = _json.loads(raw_json)
            if isinstance(data, list):
                return data
        except _json.JSONDecodeError:
            pass
        return []

    def _map_zone_semantic(self, raw_type: str, ox: float, oy: float, oz: float) -> str:
        """若配置了 3D 区域台账规则，将通用模态故障名映射为具体电力设备台账故障名。"""
        for rule in self.zone_rules:
            if rule.get("raw_type") != raw_type:
                continue
            if (
                float(rule.get("x_min", -1e6)) <= ox <= float(rule.get("x_max", 1e6))
                and float(rule.get("y_min", -1e6)) <= oy <= float(rule.get("y_max", 1e6))
                and float(rule.get("z_min", -1e6)) <= oz <= float(rule.get("z_max", 1e6))
            ):
                return str(rule.get("target_type", raw_type))
        return raw_type

    def _on_thermal(self, msg: Image) -> None:
        self.latest_thermal_c = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1")

    def _on_thermal_color(self, msg: Image) -> None:
        self.latest_thermal_color = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def _on_depth(self, msg: Image) -> None:
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

    def _on_info(self, msg: CameraInfo) -> None:
        self.latest_info = msg

    def _on_clearance(self, msg: Float32) -> None:
        self.latest_clearance = float(msg.data)

    def _project_3d(
        self, u: int, v: int, odom_frame: str, optical_frame: str
    ) -> Optional[Tuple[float, float, float, float]]:
        """将像素 (u, v) 结合 5x5 中值深度反投影并 TF2 变换到 odom 坐标系。"""
        if self.latest_depth is None or self.latest_info is None:
            return None
        depth_z = extract_median_depth(self.latest_depth, u, v)
        if depth_z is None:
            return None
        fx = float(self.latest_info.k[0])
        fy = float(self.latest_info.k[4])
        cx_k = float(self.latest_info.k[2])
        cy_k = float(self.latest_info.k[5])
        if fx <= 1.0 or fy <= 1.0:
            return None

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
            return (
                float(pt_odom.point.x),
                float(pt_odom.point.y),
                float(pt_odom.point.z),
                float(dist_3d),
            )
        except TransformException:
            return None

    def _append_marker(
        self, marker_arr: MarkerArray, marker_id: int, odom_frame: str,
        det: DefectDetection, rgb_col: Tuple[float, float, float], tag_text: str
    ) -> int:
        sp = Marker()
        sp.header.frame_id = odom_frame
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.ns = "power_electronics_faults"
        sp.id = marker_id
        marker_id += 1
        sp.type = Marker.SPHERE
        sp.action = Marker.ADD
        sp.pose.position = det.position_in_odom
        sp.pose.orientation.w = 1.0
        sp.scale.x = 0.40
        sp.scale.y = 0.40
        sp.scale.z = 0.40
        sp.color.r, sp.color.g, sp.color.b = rgb_col
        sp.color.a = 0.92
        marker_arr.markers.append(sp)

        tx_m = Marker()
        tx_m.header = sp.header
        tx_m.ns = "power_electronics_faults"
        tx_m.id = marker_id
        marker_id += 1
        tx_m.type = Marker.TEXT_VIEW_FACING
        tx_m.action = Marker.ADD
        tx_m.pose.position.x = det.position_in_odom.x
        tx_m.pose.position.y = det.position_in_odom.y
        tx_m.pose.position.z = det.position_in_odom.z + 0.42
        tx_m.pose.orientation.w = 1.0
        tx_m.scale.z = 0.22
        tx_m.color.r, tx_m.color.g, tx_m.color.b = rgb_col
        tx_m.color.a = 1.0
        tx_m.text = tag_text
        marker_arr.markers.append(tx_m)
        return marker_id

    def _on_rgb(self, msg: Image) -> None:
        rgb_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = rgb_frame.shape[:2]
        hsv = cv2.cvtColor(rgb_frame, cv2.COLOR_BGR2HSV)

        hotspot_thresh = float(self.get_parameter("hotspot_thresh_c").value)
        igbt_thresh = float(self.get_parameter("igbt_only_thresh_c").value)
        min_area = int(self.get_parameter("min_area_px").value)
        deadband = float(self.get_parameter("deadband_norm").value)
        odom_frame = str(self.get_parameter("odom_frame").value)
        optical_frame = str(self.get_parameter("optical_frame").value)

        # 准备右半屏红外伪彩图（同步对齐维度）
        if self.latest_thermal_color is not None and self.latest_thermal_color.shape[:2] == (h, w):
            therm_vis = self.latest_thermal_color.copy()
        elif self.latest_thermal_c is not None and self.latest_thermal_c.shape[:2] == (h, w):
            therm_vis = render_thermal_color(self.latest_thermal_c)
        else:
            therm_vis = np.zeros_like(rgb_frame)
            cv2.putText(
                therm_vis, "WAITING THERMAL STREAM...", (w // 4, h // 2),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 180), 2, cv2.LINE_AA
            )

        # 分割 RGB 橙黄色烧蚀特征 (burn_mask) 与 正红旁路告警灯 (led_mask)
        burn_mask = cv2.inRange(hsv, np.array([15, 125, 100], dtype=np.uint8), np.array([36, 255, 255], dtype=np.uint8))
        led_r1 = cv2.inRange(hsv, np.array([0, 150, 110], dtype=np.uint8), np.array([8, 255, 255], dtype=np.uint8))
        led_r2 = cv2.inRange(hsv, np.array([171, 150, 110], dtype=np.uint8), np.array([180, 255, 255], dtype=np.uint8))
        led_mask = cv2.bitwise_or(led_r1, led_r2)

        defect_arr = DefectArray()
        defect_arr.header = msg.header
        marker_arr = MarkerArray()
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        marker_arr.markers.append(clear_m)

        cx_img, cy_img = w // 2, h // 2
        db_w, db_h = int(deadband * w * 0.5), int(deadband * h * 0.5)
        for panel in (rgb_frame, therm_vis):
            cv2.line(panel, (cx_img - 16, cy_img), (cx_img + 16, cy_img), (0, 220, 0), 1)
            cv2.line(panel, (cx_img, cy_img - 16), (cx_img, cy_img + 16), (0, 220, 0), 1)
            cv2.rectangle(panel, (cx_img - db_w, cy_img - db_h), (cx_img + db_w, cy_img + db_h), (0, 200, 0), 1)

        candidates = []

        # 1. 红外热异常区域融合判定（busbar_thermal_burn vs igbt_overheat）
        if self.latest_thermal_c is not None and self.latest_thermal_c.shape[:2] == (h, w):
            hot_mask = (self.latest_thermal_c >= hotspot_thresh).astype(np.uint8) * 255
            hot_contours, _ = cv2.findContours(hot_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in hot_contours:
                area = float(cv2.contourArea(cnt))
                if area < min_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(cnt)
                roi_temp = self.latest_thermal_c[y:y + bh, x:x + bw]
                t_peak = float(np.max(roi_temp))

                # 扩展 12px 窗口检查是否与 RGB 烧蚀视觉斑块跨谱对齐
                rx0, ry0 = max(0, x - 12), max(0, y - 12)
                rx1, ry1 = min(w, x + bw + 12), min(h, y + bh + 12)
                burn_overlap = int(np.count_nonzero(burn_mask[ry0:ry1, rx0:rx1]))

                if burn_overlap >= 40:
                    candidates.append(("busbar_thermal_burn", "rgbt_fusion", 0.97, x, y, bw, bh, t_peak))
                elif t_peak >= igbt_thresh:
                    candidates.append(("igbt_overheat", "thermal_only", 0.93, x, y, bw, bh, t_peak))

        # 2. 纯 RGB 故障告警红灯判定（验证热像仪不敏感的非热告警状态）
        led_contours, _ = cv2.findContours(led_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if led_contours:
            largest_led = max(led_contours, key=cv2.contourArea)
            if float(cv2.contourArea(largest_led)) >= min_area:
                x, y, bw, bh = cv2.boundingRect(largest_led)
                t_led = 42.0
                if self.latest_thermal_c is not None and self.latest_thermal_c.shape[:2] == (h, w):
                    t_led = float(np.max(self.latest_thermal_c[y:y + bh, x:x + bw]))
                if t_led < 60.0:
                    candidates.append(("submodule_fault_led", "rgb_only", 0.92, x, y, bw, bh, t_led))

        marker_id = 1
        any_locked = False
        peak_scene_c = float(np.max(self.latest_thermal_c)) if self.latest_thermal_c is not None else 0.0

        for fault_type, source_tag, conf, x, y, bw, bh, t_val in candidates:
            u = x + bw // 2
            v = y + bh // 2
            cx_norm = (u - cx_img) / float(max(1, cx_img))
            cy_norm = (v - cy_img) / float(max(1, cy_img))
            if abs(cx_norm) <= deadband and abs(cy_norm) <= deadband:
                any_locked = True

            det = DefectDetection()
            det.header.stamp = msg.header.stamp
            det.header.frame_id = odom_frame
            det.detector_source = source_tag
            det.defect_type = fault_type
            det.confidence = float(conf)
            det.has_3d = False
            det.bbox_cx_norm = float(cx_norm)
            det.bbox_cy_norm = float(cy_norm)

            bgr_col, rgb_col = FAULT_STYLES.get(fault_type, ((230, 50, 240), (0.95, 0.20, 0.90)))
            dist_txt = ""
            pt3d = self._project_3d(u, v, odom_frame, optical_frame)
            if pt3d is not None:
                ox, oy, oz, dist_m = pt3d
                fault_type = self._map_zone_semantic(fault_type, ox, oy, oz)
                det.defect_type = fault_type
                bgr_col, rgb_col = FAULT_STYLES.get(fault_type, ((230, 50, 240), (0.95, 0.20, 0.90)))
                det.has_3d = True
                det.position_in_odom.x = ox
                det.position_in_odom.y = oy
                det.position_in_odom.z = oz
                det.distance_m = float(dist_m)
                dist_txt = f" {dist_m:.2f}m"
                marker_id = self._append_marker(
                    marker_arr, marker_id, odom_frame, det, rgb_col, f"{fault_type} ({t_val:.1f}C)"
                )

            defect_arr.defects.append(det)

            # 在左 RGB 图与右红外图上同步叠加跨谱对应框
            rgb_label = (
                f"{fault_type} [RGB BLIND]{dist_txt}"
                if source_tag == "thermal_only"
                else f"{fault_type} [{source_tag}]{dist_txt}"
            )
            therm_label = f"{fault_type} {t_val:.1f}C"

            cv2.rectangle(rgb_frame, (x, y), (x + bw, y + bh), bgr_col, 2)
            cv2.circle(rgb_frame, (u, v), 4, (0, 255, 255), -1)
            cv2.putText(
                rgb_frame, rgb_label, (max(6, x), max(22, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.46, bgr_col, 2, cv2.LINE_AA
            )

            cv2.rectangle(therm_vis, (x, y), (x + bw, y + bh), (255, 255, 255), 2)
            cv2.circle(therm_vis, (u, v), 4, (0, 255, 255), -1)
            cv2.putText(
                therm_vis, therm_label, (max(6, x), max(22, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 2, cv2.LINE_AA
            )

        # 顶部双光 HUD 状态栏
        servo_text = "IBVS: LOCKED" if any_locked else (
            "IBVS: TRACKING" if defect_arr.defects else "IBVS: SCANNING"
        )
        servo_col = (0, 255, 100) if any_locked else (0, 220, 255)
        clr_text = (
            f"Clearance: {self.latest_clearance:.2f} m"
            if self.latest_clearance is not None
            else "Clearance: -- m"
        )
        cv2.putText(rgb_frame, f"RGB VIEW | {servo_text}", (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, servo_col, 2, cv2.LINE_AA)
        cv2.putText(rgb_frame, clr_text, (12, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 235, 235), 2, cv2.LINE_AA)

        cv2.putText(
            therm_vis,
            f"THERMAL (INFERNO) | Peak {peak_scene_c:.1f} C",
            (12, 26),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            (255, 230, 120),
            2,
            cv2.LINE_AA,
        )

        # 水平拼接 1280x480 双光并排画面，中间加一道竖直分割线
        dual_img = np.hstack([rgb_frame, therm_vis])
        cv2.line(dual_img, (w, 0), (w, h), (220, 220, 220), 2)

        self.defects_pub.publish(defect_arr)
        self.marker_pub.publish(marker_arr)

        out_msg = self.bridge.cv2_to_imgmsg(dual_img, encoding="bgr8")
        out_msg.header = msg.header
        self.debug_pub.publish(out_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RgbtFusionDetectorNode()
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
