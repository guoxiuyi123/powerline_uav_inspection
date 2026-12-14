#!/usr/bin/env python3
"""
四宫格指挥大屏高清演示视频自动录制节点 (demo_video_recorder)。

功能说明：
1. 订阅第三人称全景监控 (/hall/overview_image)、双光检测大屏 (/inspection/debug_image)、
   无人机里程计 (/uav/odom)、动态 NBV 规划 (/mission/nbv_plan)、保护联动指令
   (/valve_hall/protection_cmd) 与持久化 3D 缺陷地图 (/mapping/confirmed_defects)。
2. 实时合成 1280x720 四宫格指挥画面：
   - 左上 (640x360)：Gazebo 3D 换流阀厅全景监控视角
   - 右上 (640x360)：无人机云台 RGB 可见光视觉伺服视角
   - 左下 (640x360)：INFERNO 物理红外热成像伪彩视角
   - 右下 (640x360)：实时俯视航迹图（含黄色动态 NBV 插点）+ 电力电子保护联动仪表盘
3. 随巡检任务自动开录、任务 COMPLETED 后多留白 1.5s 封装为 H.264 MP4（适配微信直发），
   并向 /demo/last_video_path 发布落盘路径。
"""

import json
import math
import os
import time
from typing import Dict, List, Optional, Tuple

import cv2
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray


def _sanitize_ascii_status(raw: str) -> str:
    """将可能含中文后缀的 ROS 状态码转为四宫格仪表板可读的干净英文状态标签。"""
    if not raw:
        return "IDLE"
    clean = "".join(ch if 32 <= ord(ch) < 127 else "" for ch in raw)
    return clean.strip("_: ") or "RUNNING"


class DemoVideoRecorderNode(Node):
    """四宫格 1280x720 高清演示 MP4 自动合成录制节点。"""

    def __init__(self) -> None:
        super().__init__("demo_video_recorder")

        self.declare_parameter(
            "output_video_path",
            "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/demos/valve_hall_rgbt_demo.mp4",
        )
        self.declare_parameter("fps", 10.0)
        self.declare_parameter("auto_record_on_mission", True)
        self.declare_parameter("scene_profile", "valve_hall")

        self.output_video_path = str(self.get_parameter("output_video_path").value).strip()
        self.fps = max(5.0, float(self.get_parameter("fps").value))
        self.auto_record = bool(self.get_parameter("auto_record_on_mission").value)
        self.scene_profile = str(self.get_parameter("scene_profile").value).strip().lower()

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.latest_overview: Optional[np.ndarray] = None
        self.latest_rgb_panel: Optional[np.ndarray] = None
        self.latest_therm_panel: Optional[np.ndarray] = None

        self.uav_pose: Optional[Tuple[float, float, float, float]] = None
        self.flight_trail: List[Tuple[float, float]] = []
        self.nbv_points: List[Tuple[float, float, float, float]] = []  # (wx, wy, fx, fy)
        self.confirmed_faults: List[Tuple[str, float, float]] = []
        self.mission_status: str = "IDLE"
        self.nbv_replan_count: int = 0
        self.protection_count: int = 0
        self.cooling_verified_count: int = 0
        self.last_protection_code: str = (
            "MONITORING" if self.scene_profile == "microgrid_aidc" else "NONE (NORMAL OPERATION)"
        )

        self.latest_thd_pct: float = 2.6
        self.latest_aidc_mw: float = 4.2
        self.latest_t_peak: float = 42.0
        self.thd_history: List[float] = []
        self.temp_history: List[float] = []

        self.writer: Optional[cv2.VideoWriter] = None
        self.is_recording: bool = False
        self.finish_deadline: Optional[float] = None
        self.frames_written: int = 0
        self.last_exported_path: str = ""

        self.create_subscription(Image, "/hall/overview_image", self._on_overview, sensor_qos)
        self.create_subscription(Image, "/inspection/debug_image", self._on_debug_image, 5)
        self.create_subscription(Odometry, "/uav/odom", self._on_odom, 10)
        self.create_subscription(String, "/mission/status", self._on_status, 10)
        self.create_subscription(String, "/mission/nbv_plan", self._on_nbv_plan, 10)
        self.create_subscription(String, "/valve_hall/protection_cmd", self._on_protection, 10)
        self.create_subscription(MarkerArray, "/mapping/confirmed_defects", self._on_confirmed, 10)
        self.create_subscription(String, "/microgrid/telemetry", self._on_telemetry, 10)
        self.create_subscription(String, "/microgrid/thermal_state", self._on_thermal_state, 10)
        self.create_subscription(String, "/mission/cooling_verified", self._on_cooling_verified, 10)

        self.video_path_pub = self.create_publisher(String, "/demo/last_video_path", 10)

        self.timer = self.create_timer(1.0 / self.fps, self._on_tick)
        self.get_logger().info(
            f"demo_video_recorder 已就绪：目标文件={self.output_video_path}, fps={self.fps:.1f}"
        )

    def _on_overview(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        self.latest_overview = cv2.resize(img, (640, 360))

    def _on_debug_image(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = img.shape[:2]
        if w >= 1000:
            half = w // 2
            self.latest_rgb_panel = cv2.resize(img[:, :half], (640, 360))
            self.latest_therm_panel = cv2.resize(img[:, half:], (640, 360))
        else:
            self.latest_rgb_panel = cv2.resize(img, (640, 360))

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        self.uav_pose = (float(p.x), float(p.y), float(p.z), yaw)
        if self.is_recording:
            if not self.flight_trail or math.hypot(p.x - self.flight_trail[-1][0], p.y - self.flight_trail[-1][1]) >= 0.12:
                self.flight_trail.append((float(p.x), float(p.y)))
                if len(self.flight_trail) > 600:
                    self.flight_trail.pop(0)

    def _on_nbv_plan(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            fp = data.get("fault_pos", {})
            fx, fy = float(fp.get("x", 0.0)), float(fp.get("y", 0.0))
            for wp in data.get("nbv_waypoints", []):
                self.nbv_points.append((float(wp["x"]), float(wp["y"]), fx, fy))
            self.nbv_replan_count += 1
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            pass

    def _on_protection(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            code = str(data.get("action_code", "")).strip()
            if code:
                self.last_protection_code = code
                self.protection_count += 1
        except json.JSONDecodeError:
            pass

    def _on_confirmed(self, msg: MarkerArray) -> None:
        faults: List[Tuple[str, float, float]] = []
        for m in msg.markers:
            if m.type == m.TEXT_VIEW_FACING and m.text:
                faults.append((m.text, float(m.pose.position.x), float(m.pose.position.y)))
        self.confirmed_faults = faults

    def _on_telemetry(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.latest_thd_pct = float(d.get("thd_pct", self.latest_thd_pct))
            self.latest_aidc_mw = float(d.get("aidc_mw", self.latest_aidc_mw))
            if self.is_recording:
                self.thd_history.append(self.latest_thd_pct)
                if len(self.thd_history) > 160:
                    self.thd_history.pop(0)
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _on_thermal_state(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            temps = d.get("temps", {})
            if isinstance(temps, dict) and temps:
                self.latest_t_peak = float(max(float(v) for v in temps.values()))
                if self.is_recording:
                    self.temp_history.append(self.latest_t_peak)
                    if len(self.temp_history) > 160:
                        self.temp_history.pop(0)
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _on_cooling_verified(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            if d.get("verified", False):
                self.cooling_verified_count += 1
        except json.JSONDecodeError:
            pass

    def _on_status(self, msg: String) -> None:
        prev = self.mission_status
        self.mission_status = msg.data
        if not self.auto_record:
            return

        is_active = self.mission_status not in ("", "IDLE", "COMPLETED") and not self.mission_status.startswith("FAILED")
        was_done = prev in ("", "IDLE", "COMPLETED") or prev.startswith("FAILED")

        if is_active and was_done and not self.is_recording:
            self._start_recording()
        elif self.mission_status == "COMPLETED" and self.is_recording and self.finish_deadline is None:
            self.finish_deadline = time.monotonic() + 1.5

    def _start_recording(self) -> None:
        os.makedirs(os.path.dirname(self.output_video_path), exist_ok=True)
        self.flight_trail.clear()
        self.nbv_points.clear()
        self.nbv_replan_count = 0
        self.protection_count = 0
        self.cooling_verified_count = 0
        self.thd_history.clear()
        self.temp_history.clear()
        self.last_protection_code = (
            "MONITORING" if self.scene_profile == "microgrid_aidc" else "NONE (MONITORING)"
        )
        self.frames_written = 0
        self.finish_deadline = None
        self.last_exported_path = ""

        writer = cv2.VideoWriter(
            self.output_video_path,
            cv2.VideoWriter_fourcc(*"avc1"),
            self.fps,
            (1280, 720),
        )
        if not writer.isOpened():
            writer.release()
            writer = cv2.VideoWriter(
                self.output_video_path,
                cv2.VideoWriter_fourcc(*"mp4v"),
                self.fps,
                (1280, 720),
            )
        self.writer = writer
        self.is_recording = writer.isOpened()
        if self.is_recording:
            self.get_logger().info(f"四宫格演示视频已开始自动录制 -> {self.output_video_path}")
        else:
            self.get_logger().error("VideoWriter 打开失败，无法录制演示 MP4。")

    def _stop_recording(self) -> None:
        if self.writer is not None:
            self.writer.release()
            self.writer = None
        self.is_recording = False
        self.finish_deadline = None
        if os.path.isfile(self.output_video_path):
            self.last_exported_path = self.output_video_path
            size_mb = os.path.getsize(self.output_video_path) / (1024.0 * 1024.0)
            self.get_logger().info(
                f"四宫格 MP4 录制完成：{self.output_video_path} "
                f"(frames={self.frames_written}, size={size_mb:.2f} MB)"
            )
            self.video_path_pub.publish(String(data=self.last_exported_path))

    @staticmethod
    def _world_to_map(wx: float, wy: float) -> Tuple[int, int]:
        """将换流阀大厅世界坐标 x∈[-6.5,16.5], y∈[-5.6,5.6] 映射到右下俯视面板 [20..620, 14..210]。"""
        px = int(round(20.0 + ((wx - (-6.5)) / 23.0) * 600.0))
        py = int(round(210.0 - ((wy - (-5.6)) / 11.2) * 196.0))
        return max(10, min(630, px)), max(10, min(215, py))

    def _render_dashboard_panel(self) -> np.ndarray:
        """渲染右下象限 640x360 俯视重规划航迹图 + 电力电子保护联动仪表盘。"""
        panel = np.full((360, 640, 3), (24, 28, 34), dtype=np.uint8)

        map_y1 = 176 if self.scene_profile == "microgrid_aidc" else 218
        cv2.rectangle(panel, (10, 8), (630, map_y1), (34, 39, 48), -1)
        cv2.rectangle(panel, (10, 8), (630, map_y1), (75, 85, 100), 1)

        def _m(wx: float, wy: float) -> Tuple[int, int]:
            px, py = self._world_to_map(wx, wy)
            if self.scene_profile == "microgrid_aidc":
                py = int(round(12.0 + ((py - 14.0) / 196.0) * 158.0))
            return px, max(12, min(map_y1 - 4, py))

        # 绘制停机坪 H
        if self.scene_profile == "microgrid_aidc":
            hx0, hy0 = _m(-5.0, 0.8)
            hx1, hy1 = _m(-3.4, -0.8)
            hc = _m(-4.2, 0.0)
            equip_boxes = [
                ("WIND", -4.6, -4.9),
                ("PV", -2.2, -4.9),
                ("BESS", 1.0, -3.8),
                ("PCC GRID", 7.5, -3.8),
                ("FEEDER 6.2m", 13.5, -3.8),
                ("AIDC RACK", 3.0, 3.8),
                ("AIDC BUS", 9.5, 3.8),
            ]
        else:
            hx0, hy0 = _m(-4.55, 0.75)
            hx1, hy1 = _m(-3.05, -0.75)
            hc = _m(-3.8, 0.0)
            equip_boxes = [
                ("N1", 0.5, -3.8),
                ("N2 BUS", 6.5, -3.8),
                ("N3 OK", 12.5, -3.8),
                ("S2", 4.5, 3.8),
                ("S1", 12.5, 3.8),
            ]

        cv2.rectangle(panel, (hx0, hy0), (hx1, hy1), (150, 75, 30), -1)
        cv2.rectangle(panel, (hx0, hy0), (hx1, hy1), (40, 200, 240), 1)
        cv2.putText(panel, "H", (hc[0] - 5, hc[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)

        if self.scene_profile == "microgrid_aidc":
            w0 = _m(16.0, -3.8)
            w1 = _m(16.0, 3.8)
            cv2.line(panel, w0, w1, (100, 180, 220), 2, cv2.LINE_AA)

        for label, ex, ey in equip_boxes:
            p0 = _m(ex - 1.35, ey + 0.72)
            p1 = _m(ex + 1.35, ey - 0.72)
            cv2.rectangle(panel, p0, p1, (70, 76, 86), -1)
            cv2.rectangle(panel, p0, p1, (140, 150, 165), 1)
            cp = _m(ex - 1.0, ey)
            cv2.putText(panel, label, (cp[0], cp[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (215, 220, 225), 1, cv2.LINE_AA)

        # 绘制实际飞行航迹（青色）
        if len(self.flight_trail) >= 2:
            pts = np.array([_m(x, y) for x, y in self.flight_trail], dtype=np.int32)
            cv2.polylines(panel, [pts], False, (230, 210, 60), 2, cv2.LINE_AA)

        # 绘制视觉驱动动态 NBV 插点（亮黄色圆点 + 连向目标线）
        for nx, ny, fx, fy in self.nbv_points:
            np_pt = _m(nx, ny)
            fp_pt = _m(fx, fy)
            cv2.line(panel, np_pt, fp_pt, (0, 235, 255), 1, cv2.LINE_AA)
            cv2.circle(panel, np_pt, 5, (0, 235, 255), -1)

        # 绘制已确认 3D 故障位置
        for idx, (text, fx, fy) in enumerate(self.confirmed_faults, start=1):
            fp = _m(fx, fy)
            if "burn" in text:
                col = (20, 120, 255)
            elif "led" in text:
                col = (40, 40, 255)
            else:
                col = (230, 60, 240)
            cv2.circle(panel, fp, 6, col, -1)
            cv2.circle(panel, fp, 7, (255, 255, 255), 1)
            cv2.putText(panel, f"F{idx}", (fp[0] + 7, fp[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 255, 255), 1, cv2.LINE_AA)

        # 绘制当前无人机坐标与朝向箭头
        if self.uav_pose is not None:
            ux, uy, uz, uyaw = self.uav_pose
            up = _m(ux, uy)
            ax = int(up[0] + 15.0 * math.cos(uyaw))
            ay = int(up[1] - 15.0 * math.sin(uyaw))
            cv2.circle(panel, up, 5, (60, 255, 110), -1)
            cv2.arrowedLine(panel, up, (ax, ay), (80, 255, 140), 2, tipLength=0.35)
            cv2.putText(
                panel, f"UAV z={uz:.1f}m", (18, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (120, 255, 160), 1, cv2.LINE_AA
            )

        cv2.putText(
            panel, "MAP: TRAIL(CYAN) | NBV(YELLOW) | FAULTS(F1..F5)", (180, 24),
            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 210, 220), 1, cv2.LINE_AA
        )

        # P6 电-热双向闭环实时双通道示波器 (THD % 与 Peak Temp °C)
        status_clean = _sanitize_ascii_status(self.mission_status)
        if self.scene_profile == "microgrid_aidc":
            cv2.rectangle(panel, (10, 182), (630, 236), (18, 22, 28), -1)
            cv2.rectangle(panel, (10, 182), (630, 236), (65, 78, 95), 1)

            if len(self.thd_history) >= 2:
                thd_pts = []
                n_pts = len(self.thd_history)
                for i, val in enumerate(self.thd_history):
                    sx = int(round(16.0 + (i / max(1, n_pts - 1)) * 395.0))
                    sy = int(round(230.0 - (min(10.0, max(1.0, val)) - 1.0) / 9.0 * 40.0))
                    thd_pts.append((sx, sy))
                cv2.polylines(panel, [np.array(thd_pts, dtype=np.int32)], False, (240, 210, 60), 2, cv2.LINE_AA)

            if len(self.temp_history) >= 2:
                t_pts = []
                n_pts = len(self.temp_history)
                for i, val in enumerate(self.temp_history):
                    sx = int(round(16.0 + (i / max(1, n_pts - 1)) * 395.0))
                    sy = int(round(230.0 - (min(100.0, max(35.0, val)) - 35.0) / 65.0 * 40.0))
                    t_pts.append((sx, sy))
                cv2.polylines(panel, [np.array(t_pts, dtype=np.int32)], False, (40, 130, 255), 2, cv2.LINE_AA)

            cv2.putText(
                panel, f"THD: {self.latest_thd_pct:.1f}%  (CYAN)", (424, 200),
                cv2.FONT_HERSHEY_SIMPLEX, 0.39, (240, 220, 80), 1, cv2.LINE_AA
            )
            cv2.putText(
                panel, f"T_max: {self.latest_t_peak:.1f}C (ORG)", (424, 218),
                cv2.FONT_HERSHEY_SIMPLEX, 0.39, (60, 150, 255), 1, cv2.LINE_AA
            )
            cv2.putText(
                panel, f"AIDC: {self.latest_aidc_mw:.1f} MW", (424, 233),
                cv2.FONT_HERSHEY_SIMPLEX, 0.36, (180, 200, 220), 1, cv2.LINE_AA
            )

            cv2.putText(
                panel, f"PHASE: {status_clean}", (16, 260),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (100, 240, 255), 2, cv2.LINE_AA
            )
            cv2.putText(
                panel,
                f"NBV: {self.nbv_replan_count}  |  FAULTS: {len(self.confirmed_faults)}  |  ALERTS: {self.protection_count}",
                (16, 284),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.44,
                (225, 230, 235),
                1,
                cv2.LINE_AA,
            )
        else:
            cv2.putText(
                panel, f"PHASE: {status_clean}", (16, 250),
                cv2.FONT_HERSHEY_SIMPLEX, 0.56, (100, 240, 255), 2, cv2.LINE_AA
            )
            cv2.putText(
                panel,
                f"NBV REPLANS: {self.nbv_replan_count}   |   CONFIRMED FAULTS: {len(self.confirmed_faults)}   |   LINK CMDS: {self.protection_count}",
                (16, 282),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (225, 230, 235),
                1,
                cv2.LINE_AA,
            )

        is_alarm = self.last_protection_code not in ("NONE (MONITORING)", "NONE (NORMAL OPERATION)", "MONITORING")
        bar_col = (25, 65, 185) if is_alarm else (45, 52, 62)
        border_col = (30, 140, 255) if is_alarm else (90, 100, 115)
        cv2.rectangle(panel, (14, 300), (626, 346), bar_col, -1)
        cv2.rectangle(panel, (14, 300), (626, 346), border_col, 1)
        bar_prefix = "FAULT ALERT (UPLINK)" if self.scene_profile == "microgrid_aidc" else "PROTECTION CMD"
        cv2.putText(
            panel,
            f"{bar_prefix}: {self.last_protection_code}",
            (24, 330),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.49 if self.scene_profile == "microgrid_aidc" else 0.52,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )
        return panel

    def _compose_quad_frame(self) -> np.ndarray:
        tl = (
            self.latest_overview.copy()
            if self.latest_overview is not None
            else np.full((360, 640, 3), 28, dtype=np.uint8)
        )
        tr = (
            self.latest_rgb_panel.copy()
            if self.latest_rgb_panel is not None
            else np.full((360, 640, 3), 28, dtype=np.uint8)
        )
        bl = (
            self.latest_therm_panel.copy()
            if self.latest_therm_panel is not None
            else np.full((360, 640, 3), 28, dtype=np.uint8)
        )
        br = self._render_dashboard_panel()

        # 左上全景加标题角标
        ov_title = "3D MICROGRID OVERVIEW" if self.scene_profile == "microgrid_aidc" else "3D HALL OVERVIEW CAM"
        cv2.rectangle(tl, (0, 0), (265, 28), (18, 22, 28), -1)
        cv2.putText(
            tl, ov_title, (10, 20),
            cv2.FONT_HERSHEY_SIMPLEX, 0.52, (120, 240, 255), 1, cv2.LINE_AA
        )

        top = np.hstack([tl, tr])
        bottom = np.hstack([bl, br])
        grid = np.vstack([top, bottom])
        cv2.line(grid, (640, 0), (640, 720), (190, 195, 205), 2)
        cv2.line(grid, (0, 360), (1280, 360), (190, 195, 205), 2)
        return grid

    def _on_tick(self) -> None:
        if self.last_exported_path:
            self.video_path_pub.publish(String(data=self.last_exported_path))

        if not self.is_recording:
            return

        frame = self._compose_quad_frame()
        if self.writer is not None:
            self.writer.write(frame)
            self.frames_written += 1

        if self.finish_deadline is not None and time.monotonic() >= self.finish_deadline:
            self._stop_recording()

    def close(self) -> None:
        if self.is_recording:
            self._stop_recording()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DemoVideoRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
