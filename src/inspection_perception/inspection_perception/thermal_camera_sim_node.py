#!/usr/bin/env python3
"""
物理级红外热成像相机仿真节点 (thermal_camera_sim)。

功能说明：
1. 订阅 /camera/depth/image_raw 与 /camera/rgb/camera_info (SensorDataQoS)，结合 6 级动态 TF2
   (`odom -> camera_optical_frame`) 将换流阀厅中的 3D 物理热源实时投影至相机平面。
2. 利用深度图执行真实 3D 遮挡剔除（避免穿墙透视），并按焦距与物距动态计算物理热扩散半径：
   sigma_px = radius_m * fx / zc，合成包含环境底温、运行器件温升与高热故障点的完整温度场 (32FC1, °C)。
3. 同步发布：
   - /camera/thermal/image_raw   (sensor_msgs/Image, encoding="32FC1", 真实摄氏温度矩阵)
   - /camera/thermal/color_image (sensor_msgs/Image, encoding="bgr8", INFERNO 伪彩 + 右侧色温标尺)
"""

import json
import math
from typing import Dict, List, Optional

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import tf2_geometry_msgs  # noqa: F401
from tf2_ros import Buffer, TransformException, TransformListener

from inspection_perception.defect_detector_node import extract_median_depth


DEFAULT_THERMAL_SOURCES = [
    {"name": "valve_a_igbt_overheat", "x": 0.0, "y": 0.85, "z": 5.20, "peak_c": 94.2, "radius_m": 0.24},
    {"name": "dc_busbar_burn", "x": 6.5, "y": 0.85, "z": 3.60, "peak_c": 86.5, "radius_m": 0.22},
    {"name": "valve_a_igbt_normal_l", "x": -0.90, "y": 0.85, "z": 5.20, "peak_c": 42.5, "radius_m": 0.20},
    {"name": "valve_a_igbt_normal_r", "x": 0.90, "y": 0.85, "z": 5.20, "peak_c": 41.8, "radius_m": 0.20},
    {"name": "valve_b_submodule_normal", "x": 13.0, "y": 0.85, "z": 3.40, "peak_c": 42.0, "radius_m": 0.22},
]


def render_thermal_color(
    temp_map: np.ndarray,
    t_min: float = 20.0,
    t_max: float = 105.0,
) -> np.ndarray:
    """将摄氏温度矩阵渲染为带右侧温标栏与最高温标注的 INFERNO 伪彩热图。"""
    norm = np.clip((temp_map - t_min) / max(1e-3, t_max - t_min), 0.0, 1.0)
    u8 = (norm * 255.0).astype(np.uint8)
    color = cv2.applyColorMap(u8, cv2.COLORMAP_INFERNO)

    h, w = color.shape[:2]
    # 在图像最右侧预留 34px 色温标尺条
    bar_x0, bar_x1 = w - 26, w - 10
    bar_y0, bar_y1 = 46, h - 24
    if bar_y1 > bar_y0 + 20:
        grad = np.linspace(255, 0, bar_y1 - bar_y0, dtype=np.uint8).reshape(-1, 1)
        grad_img = cv2.applyColorMap(np.repeat(grad, bar_x1 - bar_x0, axis=1), cv2.COLORMAP_INFERNO)
        color[bar_y0:bar_y1, bar_x0:bar_x1] = grad_img
        cv2.rectangle(color, (bar_x0, bar_y0), (bar_x1, bar_y1), (235, 235, 235), 1)
        cv2.putText(
            color, f"{int(t_max)}C", (w - 48, bar_y0 - 6),
            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (240, 240, 240), 1, cv2.LINE_AA
        )
        cv2.putText(
            color, f"{int(t_min)}C", (w - 44, bar_y1 + 14),
            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (240, 240, 240), 1, cv2.LINE_AA
        )

    peak_c = float(np.max(temp_map))
    cv2.putText(
        color,
        f"T_max: {peak_c:.1f} C",
        (14, h - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (180, 245, 255) if peak_c < 65.0 else (120, 220, 255),
        2,
        cv2.LINE_AA,
    )
    return color


class ThermalCameraSimNode(Node):
    """基于 3D 热源投影与深度遮挡校验的红外热像仪仿真节点。"""

    def __init__(self) -> None:
        super().__init__("thermal_camera_sim")

        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/rgb/camera_info")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("optical_frame", "camera_optical_frame")
        self.declare_parameter("ambient_temp_c", 26.5)
        self.declare_parameter("min_display_c", 20.0)
        self.declare_parameter("max_display_c", 105.0)
        self.declare_parameter(
            "thermal_sources_json",
            json.dumps(DEFAULT_THERMAL_SOURCES, ensure_ascii=False),
        )

        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.optical_frame = str(self.get_parameter("optical_frame").value)
        self.ambient_temp_c = float(self.get_parameter("ambient_temp_c").value)
        self.min_display_c = float(self.get_parameter("min_display_c").value)
        self.max_display_c = float(self.get_parameter("max_display_c").value)
        self.thermal_sources: List[Dict] = self._parse_sources(
            str(self.get_parameter("thermal_sources_json").value)
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.latest_info: Optional[CameraInfo] = None
        self.rng = np.random.default_rng(42)
        self.dynamic_temps: Dict[str, float] = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), self._on_info, sensor_qos
        )
        self.create_subscription(
            Image, str(self.get_parameter("depth_topic").value), self._on_depth, sensor_qos
        )
        self.create_subscription(
            String, "/microgrid/thermal_state", self._on_thermal_state, 10
        )

        self.thermal_raw_pub = self.create_publisher(Image, "/camera/thermal/image_raw", sensor_qos)
        self.thermal_color_pub = self.create_publisher(Image, "/camera/thermal/color_image", sensor_qos)

        self.get_logger().info(
            f"thermal_camera_sim 已启动：加载物理热源 {len(self.thermal_sources)} 个，"
            f"环境底温 {self.ambient_temp_c:.1f} °C。"
        )

    @staticmethod
    def _parse_sources(raw_json: str) -> List[Dict]:
        try:
            data = json.loads(raw_json)
            if isinstance(data, list):
                return data
        except json.JSONDecodeError:
            pass
        return list(DEFAULT_THERMAL_SOURCES)

    def _on_info(self, msg: CameraInfo) -> None:
        self.latest_info = msg

    def _on_thermal_state(self, msg: String) -> None:
        """接收电-热耦合引擎实时求解的各节点温度，覆盖静态基准峰值。"""
        try:
            data = json.loads(msg.data)
            temps = data.get("temps", {})
            if isinstance(temps, dict):
                for k, v in temps.items():
                    self.dynamic_temps[str(k)] = float(v)
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _on_depth(self, msg: Image) -> None:
        if self.latest_info is None:
            return

        depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        depth_f = depth_img.astype(np.float32)
        if depth_img.dtype == np.uint16:
            depth_f = depth_f / 1000.0

        h, w = depth_f.shape[:2]
        fx = float(self.latest_info.k[0])
        fy = float(self.latest_info.k[4])
        cx = float(self.latest_info.k[2])
        cy = float(self.latest_info.k[5])
        if fx <= 1.0 or fy <= 1.0:
            return

        # 构造基础热场：环境温度 + 电力设备表面微温升 (近处设备约 33°C) + 轻度物理传感器噪声
        temp_map = np.full((h, w), self.ambient_temp_c, dtype=np.float32)
        equip_mask = np.isfinite(depth_f) & (depth_f > 0.3) & (depth_f < 10.5)
        temp_map[equip_mask] += 6.0
        temp_map += self.rng.normal(0.0, 0.32, size=(h, w)).astype(np.float32)

        for src in self.thermal_sources:
            pt_odom = PointStamped()
            pt_odom.header.frame_id = self.odom_frame
            pt_odom.header.stamp = rclpy.time.Time().to_msg()
            pt_odom.point.x = float(src["x"])
            pt_odom.point.y = float(src["y"])
            pt_odom.point.z = float(src["z"])

            try:
                pt_opt = self.tf_buffer.transform(pt_odom, self.optical_frame)
            except TransformException:
                continue

            xc = float(pt_opt.point.x)
            yc = float(pt_opt.point.y)
            zc = float(pt_opt.point.z)
            if zc <= 0.35 or zc >= 24.0:
                continue

            u = fx * xc / zc + cx
            v = fy * yc / zc + cy
            radius_m = max(0.08, float(src.get("radius_m", 0.22)))
            sigma_px = max(6.0, min(95.0, radius_m * fx / zc))
            half_extent = int(math.ceil(sigma_px * 3.0))

            if u < -half_extent or u >= w + half_extent or v < -half_extent or v >= h + half_extent:
                continue

            # 利用中心夹紧像素深度执行遮挡校验，防止热源穿透阀塔主体被背面看到
            uc = int(max(0, min(w - 1, round(u))))
            vc = int(max(0, min(h - 1, round(v))))
            d_check = extract_median_depth(depth_f, uc, vc, half_win=2)
            if d_check is not None and (d_check + 1.25) < zc:
                continue

            x0 = max(0, int(math.floor(u - half_extent)))
            x1 = min(w, int(math.ceil(u + half_extent + 1)))
            y0 = max(0, int(math.floor(v - half_extent)))
            y1 = min(h, int(math.ceil(v + half_extent + 1)))
            if x1 <= x0 or y1 <= y0:
                continue

            xs = np.arange(x0, x1, dtype=np.float32)[None, :]
            ys = np.arange(y0, y1, dtype=np.float32)[:, None]
            gauss = np.exp(-(((xs - u) ** 2 + (ys - v) ** 2) / (2.0 * sigma_px * sigma_px)))

            src_name = str(src.get("name", ""))
            peak_c = float(self.dynamic_temps.get(src_name, src.get("peak_c", 85.0)))
            base_local = self.ambient_temp_c + 6.0
            heat_patch = base_local + (peak_c - base_local) * gauss
            temp_map[y0:y1, x0:x1] = np.maximum(temp_map[y0:y1, x0:x1], heat_patch)

        # 发布 32FC1 真实温度矩阵（供融合算法精测温）与伪彩可视化图
        raw_msg = self.bridge.cv2_to_imgmsg(temp_map, encoding="32FC1")
        raw_msg.header = msg.header
        self.thermal_raw_pub.publish(raw_msg)

        color_bgr = render_thermal_color(temp_map, self.min_display_c, self.max_display_c)
        color_msg = self.bridge.cv2_to_imgmsg(color_bgr, encoding="bgr8")
        color_msg.header = msg.header
        self.thermal_color_pub.publish(color_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ThermalCameraSimNode()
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
