#!/usr/bin/env python3
"""
自主巡检任务编排与视觉驱动动态 NBV 重规划节点 (corridor_mission_runner)。

功能说明：
1. 读取 waypoints_json 定义的多段 3D 巡检航线并依次执行。
2. 提供 /mission/start_patrol (std_srvs/srv/Trigger) 服务启动全自动巡检（或 auto_start=True 自启）。
3. 当 enable_dynamic_nbv=True（换流阀双光演示模式）时：
   - 在各观测点开启 IBVS 悬停取证期间实时监听 /inspection/defects；
   - 若检出新的严重热故障 (igbt_overheat / busbar_thermal_burn)，立即发布电力电子保护联动指令
     (/valve_hall/protection_cmd)，并基于故障 3D 坐标与带电净空法向动态插入左右对称双视角
     近距复检航点 (Next-Best-View, NBV_L / NBV_R) 广播到 /mission/nbv_plan 后立即插队执行；
   - 若检出旁路红灯故障 (submodule_fault_led)，发布继电器核查指令 (CHECK_BYPASS_RELAY)；
   - 全部立体巡检与动态复检完成后自动返航降落归巢 (RTL)，并导出诊断报告。
"""

from datetime import datetime
import json
import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from inspection_interfaces.action import FlyToWaypoint3D
from inspection_interfaces.msg import DefectArray
from inspection_interfaces.srv import GenerateReport, SetGimbalAngle
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


DEFAULT_WAYPOINTS: List[Dict[str, Any]] = [
    {"name": "WP1_1号塔鸟巢观测", "x": -4.2, "y": 2.6, "z": 7.4, "yaw": 0.0, "hover_sec": 3.0, "servo": True},
    {"name": "WP2_绕1号塔外侧通道", "x": 1.0, "y": 5.6, "z": 7.4, "yaw": 0.0, "hover_sec": 0.4, "servo": False},
    {"name": "WP3_跨中导线异物观测", "x": 6.0, "y": 5.4, "z": 6.4, "yaw": -0.75, "hover_sec": 3.5, "servo": True},
    {"name": "WP4_安全高空跨越地线", "x": 11.5, "y": 2.6, "z": 11.2, "yaw": 0.0, "hover_sec": 0.4, "servo": False},
    {"name": "WP5_高空切至2号塔左侧", "x": 13.5, "y": -2.6, "z": 11.2, "yaw": 0.0, "hover_sec": 0.4, "servo": False},
    {"name": "WP6_2号塔破损绝缘子观测", "x": 13.8, "y": -2.6, "z": 6.7, "yaw": 0.0, "hover_sec": 3.5, "servo": True},
]

PROTECTION_MAP: Dict[str, Tuple[str, str]] = {
    "igbt_overheat": ("DERATE_SUBMODULE_30PCT", "检测到 IGBT 隐性热过载，联动子模块降额 30% 并增强阀冷风量"),
    "busbar_thermal_burn": ("ALARM_BUSBAR_THERMAL_RUNAWAY", "检测到直流母排焦灼过热，触发母排热失控告警并记录定位"),
    "submodule_fault_led": ("CHECK_BYPASS_RELAY", "检测到子模块旁路故障红灯，提示核查旁路晶闸管/继电器状态"),
    "bess_pcs_overheat": ("ALERT_L1_BESS_PCS_HOTSPOT", "检出储能 PCS 隐性过热，已3D定位并上报后台运维接口"),
    "pcc_terminal_burn": ("ALERT_L1_PCC_THERMAL_BURN", "检出并网节点 PCC 谐波烧蚀过热，已定位并推送运维核查告警"),
    "feeder_joint_overheat": ("ALERT_L2_FEEDER_JOINT_HOT", "检出 6.2m 架空配网接头集肤发热，已上报线路巡检工单"),
    "aidc_busbar_overheat": ("ALERT_L1_AIDC_BUSBAR_HOT", "绕柱补拍检出 AIDC 配电铜排 3 次谐波过热，已上报告警"),
    "aidc_fault_led": ("ALERT_L2_AIDC_CABINET_LED", "检出 AIDC 配电柜外观故障红灯告警，已推送运维核查"),
}

THERMAL_NBV_FAULT_TYPES = {
    "igbt_overheat",
    "busbar_thermal_burn",
    "bess_pcs_overheat",
    "pcc_terminal_burn",
    "feeder_joint_overheat",
    "aidc_busbar_overheat",
}

FAULT_TO_THERMAL_KEY: Dict[str, str] = {
    "bess_pcs_overheat": "bess_pcs_hot",
    "pcc_terminal_burn": "pcc_burn_hot",
    "feeder_joint_overheat": "feeder_joint_hot",
    "aidc_busbar_overheat": "aidc_busbar_hot",
}


def wait_future_event(future, timeout_sec: float):
    """在已运行的 MultiThreadedExecutor 后台线程中安全同步等待 Future。"""
    ev = threading.Event()
    future.add_done_callback(lambda _: ev.set())
    if not ev.wait(timeout=timeout_sec):
        return None
    return future.result()


def _clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


class CorridorMissionRunnerNode(Node):
    """支持预设航线与视觉驱动动态 NBV 重规划的自主巡检调度节点。"""

    def __init__(self) -> None:
        super().__init__("corridor_mission_runner")

        self.declare_parameter("waypoints_json", json.dumps(DEFAULT_WAYPOINTS, ensure_ascii=False))
        self.declare_parameter("auto_start", False)
        self.declare_parameter("mission_name", "corridor_patrol")

        # P5/P6 视觉驱动动态 NBV 重规划、电-热优先级调度与降温复核参数（默认关闭，保证 P3 零回归）
        self.declare_parameter("enable_dynamic_nbv", False)
        self.declare_parameter("nbv_standoff_m", 3.15)
        self.declare_parameter("nbv_lateral_offset_m", 1.25)
        self.declare_parameter("nbv_hover_sec", 1.8)
        self.declare_parameter("nbv_dedup_radius_m", 1.8)
        self.declare_parameter("enable_telemetry_priority", False)
        self.declare_parameter("cooling_verify_sec", 0.0)
        self.declare_parameter("occlusion_nbv_offset_m", 1.50)

        self.cb_group = ReentrantCallbackGroup()

        self.status_str: str = "IDLE"
        self.last_report_json: str = ""
        self._running: bool = False
        self._lock = threading.Lock()

        # 动态观测缓冲、电-热状态与深度前景遮挡检测
        self._obs_lock = threading.Lock()
        self._observing: bool = False
        self._obs_samples: List[Tuple[str, float, float, float]] = []
        self._handled_faults: List[Tuple[str, float, float, float]] = []
        self._risk_scores: Dict[str, float] = {}
        self._thermal_temps: Dict[str, float] = {}
        self._min_fg_depth_m: Optional[float] = None

        self.uav_cli = ActionClient(
            self, FlyToWaypoint3D, "/uav/fly_to_waypoint", callback_group=self.cb_group
        )
        self.gimbal_angle_cli = self.create_client(
            SetGimbalAngle, "/gimbal/set_angle", callback_group=self.cb_group
        )
        self.servo_enable_cli = self.create_client(
            SetBool, "/gimbal/set_servo_enabled", callback_group=self.cb_group
        )
        self.report_cli = self.create_client(
            GenerateReport, "/inspection/generate_report", callback_group=self.cb_group
        )

        self.start_srv = self.create_service(
            Trigger, "/mission/start_patrol", self._on_start_patrol, callback_group=self.cb_group
        )

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            DefectArray, "/inspection/defects", self._on_defects, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/microgrid/telemetry", self._on_telemetry, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/microgrid/thermal_state", self._on_thermal_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Image, "/camera/depth/image_raw", self._on_depth, sensor_qos, callback_group=self.cb_group
        )

        self.status_pub = self.create_publisher(String, "/mission/status", 10)
        self.report_pub = self.create_publisher(String, "/mission/last_report_json", 10)
        self.protection_pub = self.create_publisher(String, "/valve_hall/protection_cmd", 10)
        self.nbv_plan_pub = self.create_publisher(String, "/mission/nbv_plan", 10)
        self.cooling_pub = self.create_publisher(String, "/mission/cooling_verified", 10)

        self.timer = self.create_timer(0.5, self._on_timer, callback_group=self.cb_group)

        self._auto_timer = None
        if bool(self.get_parameter("auto_start").value):
            self._auto_timer = self.create_timer(
                3.0, self._on_auto_start_once, callback_group=self.cb_group
            )

        self.get_logger().info(
            "corridor_mission_runner 已就绪：调用 /mission/start_patrol 即可开始自主巡检。"
        )

    def _on_telemetry(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            scores = data.get("zone_risk_scores", {})
            if isinstance(scores, dict):
                self._risk_scores = {str(k): float(v) for k, v in scores.items()}
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _on_thermal_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            temps = data.get("temps", {})
            if isinstance(temps, dict):
                self._thermal_temps = {str(k): float(v) for k, v in temps.items()}
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _on_depth(self, msg: Image) -> None:
        if msg.encoding != "32FC1" or msg.width <= 0 or msg.height <= 0:
            return
        try:
            arr = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
            h, w = arr.shape
            roi = arr[h // 4 : (3 * h) // 4, w // 4 : (3 * w) // 4]
            valid = roi[np.isfinite(roi) & (roi > 0.3) & (roi < 20.0)]
            if valid.size >= 15:
                self._min_fg_depth_m = float(np.percentile(valid, 3))
        except Exception:
            pass

    def _on_defects(self, msg: DefectArray) -> None:
        if not self._observing:
            return
        with self._obs_lock:
            if not self._observing:
                return
            for det in msg.defects:
                if not det.has_3d or det.distance_m <= 0.2 or det.distance_m > 6.5:
                    continue
                p = det.position_in_odom
                self._obs_samples.append(
                    (det.defect_type, float(p.x), float(p.y), float(p.z))
                )

    def _on_timer(self) -> None:
        self.status_pub.publish(String(data=self.status_str))
        if self.last_report_json:
            self.report_pub.publish(String(data=self.last_report_json))

    def _on_auto_start_once(self) -> None:
        if self._auto_timer is not None:
            self._auto_timer.cancel()
            self._auto_timer = None
        self._trigger_mission()

    def _on_start_patrol(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        del request
        ok, msg = self._trigger_mission()
        response.success = ok
        response.message = msg
        return response

    def _trigger_mission(self):
        with self._lock:
            if self._running:
                return False, f"巡检任务正在运行中（当前状态: {self.status_str}）。"
            self._running = True
            self.status_str = "RUNNING"
            self.last_report_json = ""
        with self._obs_lock:
            self._observing = False
            self._obs_samples.clear()
            self._handled_faults.clear()

        th = threading.Thread(target=self._run_mission_worker, daemon=True)
        th.start()
        return True, "已启动全流程自主巡检任务！"

    def _call_service_sync(self, client, req, timeout_sec: float = 5.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return None
        return wait_future_event(client.call_async(req), timeout_sec)

    def _fly_waypoint_sync(self, wp: Dict[str, Any], timeout_sec: float = 35.0) -> bool:
        if not self.uav_cli.wait_for_server(timeout_sec=5.0):
            return False
        goal = FlyToWaypoint3D.Goal(
            target_x=float(wp["x"]),
            target_y=float(wp["y"]),
            target_z=float(wp["z"]),
            target_yaw=float(wp.get("yaw", 0.0)),
            use_target_yaw=True,
            position_tolerance=0.30,
        )
        gh = wait_future_event(self.uav_cli.send_goal_async(goal), 5.0)
        if gh is None or not gh.accepted:
            return False
        wrapped = wait_future_event(gh.get_result_async(), timeout_sec)
        return wrapped is not None and wrapped.result.success

    def _is_already_handled(self, ftype: str, fx: float, fy: float, fz: float, radius: float) -> bool:
        for hf_type, hx, hy, hz in self._handled_faults:
            if hf_type != ftype:
                continue
            if math.sqrt((fx - hx) ** 2 + (fy - hy) ** 2 + (fz - hz) ** 2) < radius:
                return True
        return False

    def _publish_protection(self, ftype: str, fx: float, fy: float, fz: float) -> None:
        action_code, cn_msg = PROTECTION_MAP.get(
            ftype, ("LOG_INSPECTION_ANOMALY", f"记录到异常 {ftype}")
        )
        payload = {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "fault_type": ftype,
            "action_code": action_code,
            "position": {"x": round(fx, 3), "y": round(fy, 3), "z": round(fz, 3)},
            "message": cn_msg,
        }
        if action_code.startswith("ALERT_"):
            payload["interface_mode"] = "inspection_alert_uplink"
            self.protection_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
            self.get_logger().warn(f"[分级告警上报] {action_code} @ ({fx:.2f}, {fy:.2f}, {fz:.2f}) - {cn_msg}")
        else:
            self.protection_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
            self.get_logger().warn(f"[保护联动] {action_code} @ ({fx:.2f}, {fy:.2f}, {fz:.2f}) - {cn_msg}")

    def _process_nbv_after_hover(self) -> None:
        """分析刚结束的观测帧样本；若发现新热故障则发布联动指令并立即执行对称双视角 NBV 抵近复检。"""
        with self._obs_lock:
            self._observing = False
            samples = list(self._obs_samples)
            self._obs_samples.clear()

        if not samples:
            return

        dedup_r = float(self.get_parameter("nbv_dedup_radius_m").value)
        standoff = float(self.get_parameter("nbv_standoff_m").value)
        lat_off = float(self.get_parameter("nbv_lateral_offset_m").value)
        nbv_hover = float(self.get_parameter("nbv_hover_sec").value)

        # 按类别局部聚合求质心，过滤单帧噪点 (hits >= 2)
        grouped: Dict[str, List[Tuple[float, float, float]]] = {}
        for ftype, px, py, pz in samples:
            grouped.setdefault(ftype, []).append((px, py, pz))

        for ftype, pts in grouped.items():
            if len(pts) < 2:
                continue
            fx = sum(p[0] for p in pts) / len(pts)
            fy = sum(p[1] for p in pts) / len(pts)
            fz = sum(p[2] for p in pts) / len(pts)

            if self._is_already_handled(ftype, fx, fy, fz, dedup_r):
                continue

            self._handled_faults.append((ftype, fx, fy, fz))
            tkey = FAULT_TO_THERMAL_KEY.get(ftype, "")
            t_before = self._thermal_temps.get(tkey) if tkey else None
            self._publish_protection(ftype, fx, fy, fz)

            if ftype not in THERMAL_NBV_FAULT_TYPES:
                continue

            # 基于深度前景检测识别前方立柱/结构遮挡，自适应扩大侧向 NBV 避障偏移
            occ_offset = float(self.get_parameter("occlusion_nbv_offset_m").value)
            occlusion_avoided = bool(
                self._min_fg_depth_m is not None and self._min_fg_depth_m < 2.95
            )
            eff_lat = max(lat_off, occ_offset) if occlusion_avoided else lat_off

            # 基于设备所在排面确定安全净空法向（北排 y<0 向 +Y，南排 y>0 向 -Y）
            ny = 1.0 if fy < 0.0 else -1.0
            tz = _clamp(fz, 1.6, 6.6)

            xl = fx - eff_lat
            yl = fy + ny * standoff
            yawl = math.atan2(fy - yl, fx - xl)

            xr = fx + eff_lat
            yr = fy + ny * standoff
            yawr = math.atan2(fy - yr, fx - xr)

            nbv_wps = [
                {"name": f"NBV_L_{ftype}", "x": xl, "y": yl, "z": tz, "yaw": yawl, "hover_sec": nbv_hover},
                {"name": f"NBV_R_{ftype}", "x": xr, "y": yr, "z": tz, "yaw": yawr, "hover_sec": nbv_hover},
            ]
            plan_msg = {
                "fault_type": ftype,
                "occlusion_avoided": occlusion_avoided,
                "fault_pos": {"x": round(fx, 3), "y": round(fy, 3), "z": round(fz, 3)},
                "nbv_waypoints": [
                    {"name": w["name"], "x": round(w["x"], 2), "y": round(w["y"], 2), "z": round(w["z"], 2)}
                    for w in nbv_wps
                ],
            }
            self.nbv_plan_pub.publish(String(data=json.dumps(plan_msg, ensure_ascii=False)))
            self.get_logger().info(
                f"[视觉驱动重规划 NBV{'(遮挡避让)' if occlusion_avoided else ''}] 为 {ftype} 动态插入双视角复检: "
                f"L({xl:.2f},{yl:.2f},{tz:.2f}) -> R({xr:.2f},{yr:.2f},{tz:.2f})"
            )

            self.status_str = f"REPLANNING_NBV:{ftype}"
            for nwp in nbv_wps:
                if not rclpy.ok():
                    return
                self._call_service_sync(
                    self.gimbal_angle_cli, SetGimbalAngle.Request(yaw_rad=0.0, pitch_rad=0.0)
                )
                self._fly_waypoint_sync(nwp, timeout_sec=30.0)
                self._call_service_sync(self.servo_enable_cli, SetBool.Request(data=True))
                time.sleep(float(nwp["hover_sec"]))

            # 闭环降温复核：额外悬停观察热点是否随保护指令显著降温
            cool_sec = float(self.get_parameter("cooling_verify_sec").value)
            if cool_sec > 0.0 and t_before is not None and tkey:
                self.status_str = f"VERIFYING_COOLING:{ftype}"
                time.sleep(cool_sec)
                t_after = self._thermal_temps.get(tkey)
                if t_after is not None:
                    delta_t = float(t_before) - float(t_after)
                    cool_payload = {
                        "fault_type": ftype,
                        "thermal_key": tkey,
                        "t_before": round(float(t_before), 2),
                        "t_after": round(float(t_after), 2),
                        "delta_t": round(delta_t, 2),
                        "verified": bool(delta_t >= 8.0),
                    }
                    self.cooling_pub.publish(String(data=json.dumps(cool_payload, ensure_ascii=False)))
                    self.get_logger().info(
                        f"[闭环降温复核] {ftype}: {t_before:.1f}°C -> {t_after:.1f}°C (ΔT={delta_t:.1f}°C)"
                    )

    def _maybe_reorder_queue(self, queue: List[Dict[str, Any]]) -> bool:
        """基于 /microgrid/telemetry 实时风险分动态调整高危设备巡检优先级。"""
        deadline = time.time() + 5.0
        while not self._risk_scores and time.time() < deadline and rclpy.ok():
            time.sleep(0.1)
        if not self._risk_scores:
            return False
        idx_bess = next((i for i, w in enumerate(queue) if w.get("name") == "WP2_BESS_PCS_STORAGE"), -1)
        idx_pcc = next((i for i, w in enumerate(queue) if w.get("name") == "WP3_PCC_GRID_NODE"), -1)
        if idx_bess >= 0 and idx_pcc >= 0 and idx_bess < idx_pcc:
            r_pcc = self._risk_scores.get("pcc_burn_hot", 0.0)
            r_bess = self._risk_scores.get("bess_pcs_hot", 0.0)
            if r_pcc > r_bess:
                queue[idx_bess], queue[idx_pcc] = queue[idx_pcc], queue[idx_bess]
                self.status_str = "PRIORITY_REORDERED:PCC_FIRST"
                self.status_pub.publish(String(data=self.status_str))
                self.get_logger().warn(
                    f"[电气告警动态调度] PCC 并网节点风险({r_pcc:.1f}) > 储能({r_bess:.1f})，优先前往 PCC 投入 APF！"
                )
                time.sleep(0.6)
        return True

    def _run_mission_worker(self) -> None:
        try:
            waypoints = json.loads(str(self.get_parameter("waypoints_json").value))
            mission_name = str(self.get_parameter("mission_name").value)
            dynamic_nbv = bool(self.get_parameter("enable_dynamic_nbv").value)
            use_tele_prio = bool(self.get_parameter("enable_telemetry_priority").value)

            queue = list(waypoints)
            total_cnt = len(queue)
            idx = 0
            reordered_done = False

            while queue:
                if not rclpy.ok():
                    return
                wp = queue.pop(0)
                idx += 1
                wp_name = wp.get("name", f"WP{idx}")
                self.status_str = f"FLYING:{wp_name}"
                self.get_logger().info(
                    f"[巡检进度 {idx}/{total_cnt}] 飞往 {wp_name} ({wp['x']}, {wp['y']}, {wp['z']})"
                )

                self._call_service_sync(
                    self.gimbal_angle_cli, SetGimbalAngle.Request(yaw_rad=0.0, pitch_rad=0.0)
                )

                ok = self._fly_waypoint_sync(wp, timeout_sec=35.0)
                if not ok:
                    self.get_logger().warn(f"航点 {wp_name} 未在时限内精确抵达，继续下一航点。")

                if wp.get("servo", False):
                    self.status_str = f"INSPECTING:{wp_name}"
                    self._call_service_sync(self.servo_enable_cli, SetBool.Request(data=True))

                    if dynamic_nbv:
                        with self._obs_lock:
                            self._obs_samples.clear()
                            self._observing = True

                    hover_sec = float(wp.get("hover_sec", 3.0))
                    self.get_logger().info(f"已抵达观测点 {wp_name}，开启 IBVS 悬停取证 {hover_sec:.1f} 秒...")
                    time.sleep(hover_sec)

                    if dynamic_nbv:
                        self._process_nbv_after_hover()
                else:
                    time.sleep(float(wp.get("hover_sec", 0.3)))

                if use_tele_prio and (not reordered_done):
                    if self._maybe_reorder_queue(queue):
                        reordered_done = True

            # 全部立体航线与自动返航完成后：导出图文报告
            self.status_str = "GENERATING_REPORT"
            rep = self._call_service_sync(
                self.report_cli, GenerateReport.Request(mission_name=mission_name), timeout_sec=10.0
            )
            if rep is not None and rep.success:
                self.last_report_json = rep.report_json_path
                self.status_str = "COMPLETED"
                self.get_logger().info(
                    f"全流程巡检任务圆满完成！共确认 {rep.confirmed_defect_count} 处缺陷，报告：{rep.report_md_path}"
                )
            else:
                self.status_str = "FAILED:REPORT"
                self.get_logger().error("报告生成服务调用失败！")
        except Exception as ex:
            self.status_str = f"FAILED:{ex}"
            self.get_logger().error(f"巡检调度线程异常：{ex}")
        finally:
            with self._obs_lock:
                self._observing = False
            with self._lock:
                self._running = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CorridorMissionRunnerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
