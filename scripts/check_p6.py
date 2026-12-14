#!/usr/bin/env python3
"""
powerline_uav_inspection P6（「风-光-储-网-荷 AIDC」谐波致热背景双光巡检 + 遮挡感知 NBV + 分级告警上报）自动化验收脚本。

使用前请先启动 P6 系统：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    ros2 launch inspection_bringup p6_microgrid_aidc.launch.py headless:=true use_rviz:=false

然后在另一个终端运行：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p6.py"
"""

import json
import math
import os
import sys
import time
from typing import List, Tuple

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


# P6 源-网-荷-储园区 5 处故障真值坐标与期望融合模态
FAULT_TRUTH: List[Tuple[str, Tuple[float, float, float], str]] = [
    ("bess_pcs_overheat", (1.0, -2.95, 2.50), "thermal_only"),
    ("pcc_terminal_burn", (7.5, -2.95, 3.20), "rgbt_fusion"),
    ("feeder_joint_overheat", (13.5, -2.95, 6.20), "thermal_only"),
    ("aidc_busbar_overheat", (9.5, 2.95, 3.00), "thermal_only"),
    ("aidc_fault_led", (3.0, 2.95, 2.40), "rgb_only"),
]

EXPECTED_PATROL_ORDER = [
    "WP2_BESS_PCS_STORAGE",
    "WP3_PCC_GRID_NODE",
    "WP4_CLIMB_TO_FEEDER",
    "WP6_DESCEND_AIDC_BUS",
    "WP7_AIDC_CABINET_LED",
]

EXPECTED_ALERTS = {
    "ALERT_L1_BESS_PCS_HOTSPOT",
    "ALERT_L1_PCC_THERMAL_BURN",
    "ALERT_L2_FEEDER_JOINT_HOT",
    "ALERT_L1_AIDC_BUSBAR_HOT",
    "ALERT_L2_AIDC_CABINET_LED",
}


class P6Verifier(Node):
    """P6 源-网-荷-储谐波致热背景双光巡检、遮挡绕飞 NBV 与分级告警上报验收节点。"""

    def __init__(self) -> None:
        super().__init__("p6_verifier")
        self.mission_status: str = ""
        self.flying_sequence: List[str] = []
        self.report_json_path: str = ""
        self.demo_video_path: str = ""
        self.nbv_plans: List[dict] = []
        self.alert_cmds: List[dict] = []
        self.cooling_events: List[dict] = []
        self.max_thd_seen: float = 0.0
        self.max_aidc_mw: float = 0.0
        self.telemetry_ready: bool = False

        self.create_subscription(String, "/mission/status", self._on_status, 10)
        self.create_subscription(String, "/mission/last_report_json", self._on_report, 10)
        self.create_subscription(String, "/demo/last_video_path", self._on_video, 10)
        self.create_subscription(String, "/mission/nbv_plan", self._on_nbv, 10)
        self.create_subscription(String, "/valve_hall/protection_cmd", self._on_alert, 10)
        self.create_subscription(String, "/microgrid/telemetry", self._on_tele, 10)
        self.create_subscription(String, "/mission/cooling_verified", self._on_cool, 10)

        self.start_cli = self.create_client(Trigger, "/mission/start_patrol")
        self.reset_cli = self.create_client(Trigger, "/mapping/reset_map")

    def _on_status(self, msg: String) -> None:
        if msg.data != self.mission_status:
            self.mission_status = msg.data
            if self.mission_status.startswith("FLYING:"):
                wp_name = self.mission_status.split(":", 1)[1]
                self.flying_sequence.append(wp_name)
            print(f"  [状态更新] {self.mission_status}")

    def _on_report(self, msg: String) -> None:
        self.report_json_path = msg.data

    def _on_video(self, msg: String) -> None:
        self.demo_video_path = msg.data

    def _on_nbv(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.nbv_plans.append(d)
            occ = " [遮挡避让]" if d.get("occlusion_avoided") else ""
            print(f"  [NBV 重规划{occ}] {d.get('fault_type')} -> {len(d.get('nbv_waypoints', []))} 个近距复检点")
        except json.JSONDecodeError:
            pass

    def _on_alert(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self.alert_cmds.append(d)
            print(f"  [分级告警上报] {d.get('action_code')} ({d.get('fault_type')})")
        except json.JSONDecodeError:
            pass

    def _on_tele(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            thd = float(d.get("thd_pct", 0.0))
            aidc = float(d.get("aidc_mw", 0.0))
            self.max_thd_seen = max(self.max_thd_seen, thd)
            self.max_aidc_mw = max(self.max_aidc_mw, aidc)
            self.telemetry_ready = True
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _on_cool(self, msg: String) -> None:
        try:
            self.cooling_events.append(json.loads(msg.data))
        except json.JSONDecodeError:
            pass


def _is_subsequence(expected: List[str], actual: List[str]) -> bool:
    it = iter(actual)
    return all(item in it for item in expected)


def main() -> int:
    rclpy.init()
    node = P6Verifier()
    results = []

    try:
        print("=== powerline_uav_inspection P6 源网荷储双光巡检与分级告警验收开始 ===")
        if not node.start_cli.wait_for_service(timeout_sec=12.0):
            print("[FAIL] /mission/start_patrol 服务不可用")
            return 1

        if node.reset_cli.wait_for_service(timeout_sec=3.0):
            fr = node.reset_cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, fr, timeout_sec=3.0)

        print("正在等待 /microgrid/telemetry 与仿真时钟完全就绪...")
        tele_deadline = time.monotonic() + 25.0
        while time.monotonic() < tele_deadline and not node.telemetry_ready:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.telemetry_ready:
            print("[WARN] 未在 25s 内收到 /microgrid/telemetry，仍尝试继续触发巡检。")
        else:
            time.sleep(1.5)

        print("[1/7] 正在触发 /mission/start_patrol 启动空间顺序巡检 + 遮挡感知 NBV + 分级告警上报 + RTL...")
        fs = node.start_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fs, timeout_sec=5.0)
        resp = fs.result()
        if resp is None or not resp.success:
            print(f"[FAIL] 无法启动自主巡检：{getattr(resp, 'message', '')}")
            return 1

        deadline = time.monotonic() + 260.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.mission_status == "COMPLETED" and node.report_json_path and node.demo_video_path:
                break
            if node.mission_status.startswith("FAILED"):
                break

        if node.mission_status == "COMPLETED" and not node.demo_video_path:
            wait_v = time.monotonic() + 5.0
            while time.monotonic() < wait_v and not node.demo_video_path:
                rclpy.spin_once(node, timeout_sec=0.1)

        json_path = node.report_json_path
        md_path = json_path.replace("report.json", "inspection_report.md") if json_path else ""

        # 1. 顺序立体+跨线巡检完成与报告导出
        order_ok = _is_subsequence(EXPECTED_PATROL_ORDER, node.flying_sequence)
        if (
            node.mission_status == "COMPLETED"
            and order_ok
            and json_path
            and os.path.isfile(json_path)
            and os.path.isfile(md_path)
        ):
            results.append((
                "PASS",
                "风-光-储-网-荷 9 段顺序立体+跨线巡检与 RTL 返航完成并导出报告",
                f"航点顺序={node.flying_sequence}, 报告目录={os.path.dirname(json_path)}",
            ))
        else:
            results.append((
                "FAIL",
                "巡检任务未完成、顺序异常或未导出报告",
                f"status={node.mission_status}, order_ok={order_ok}, seq={node.flying_sequence}, json={json_path}",
            ))

        # 2. 遮挡感知动态 NBV 重规划 + 5 次分级告警上报接口触发
        alert_codes = [c.get("action_code", "") for c in node.alert_cmds]
        occ_cnt = sum(1 for p in node.nbv_plans if p.get("occlusion_avoided"))
        alerts_ok = EXPECTED_ALERTS.issubset(set(alert_codes)) and all(
            c.get("interface_mode") == "inspection_alert_uplink" for c in node.alert_cmds
        )
        if len(node.nbv_plans) >= 4 and occ_cnt >= 1 and len(node.alert_cmds) >= 5 and alerts_ok:
            results.append((
                "PASS",
                "遮挡感知动态 NBV 重规划与分级告警上报接口触发成功",
                f"NBV插点={len(node.nbv_plans)}次(遮挡避让={occ_cnt}次), 告警上报={len(node.alert_cmds)}次 {alert_codes}",
            ))
        else:
            results.append((
                "FAIL",
                "NBV 重规划、遮挡避让或分级告警上报未达标",
                f"NBV={len(node.nbv_plans)}, occ={occ_cnt}, alerts={len(node.alert_cmds)} {alert_codes}",
            ))

        # 3 & 4 & 5. 校验 5 处故障去重、3D 精度与 1280x480 双光截图
        if os.path.isfile(json_path):
            with open(json_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            defects = data.get("defects", [])

            matched_errors = []
            unmatched = 0
            used_indices = set()
            for exp_type, (gx, gy, gz), exp_src in FAULT_TRUTH:
                best_idx = -1
                best_err = 999.0
                for idx, d in enumerate(defects):
                    if idx in used_indices or d.get("defect_type") != exp_type:
                        continue
                    p = d["position_in_odom"]
                    err = math.sqrt((p["x"] - gx) ** 2 + (p["y"] - gy) ** 2 + (p["z"] - gz) ** 2)
                    if err < best_err:
                        best_err = err
                        best_idx = idx
                if best_idx >= 0 and defects[best_idx].get("detector_source") == exp_src:
                    used_indices.add(best_idx)
                    matched_errors.append((exp_type, best_err))
                else:
                    unmatched += 1

            if len(defects) == 5 and len(matched_errors) == 5 and unmatched == 0:
                results.append((
                    "PASS",
                    "5 处源网荷储故障 3D 聚类去重精准（零漏检、零重复且台账语义/模态全对）",
                    f"命中帧={[d['hits'] for d in defects]}",
                ))
            else:
                results.append((
                    "FAIL",
                    "故障聚类总数、台账类别或模态来源与预期不符",
                    f"检出数={len(defects)}, 类别={[d.get('defect_type') for d in defects]}, matched={len(matched_errors)}",
                ))

            max_err = max((e for _, e in matched_errors), default=999.0)
            err_txt = ", ".join(f"{t}={e:.2f}m" for t, e in matched_errors)
            if len(matched_errors) == 5 and max_err < 0.75:
                results.append((
                    "PASS",
                    "全部 5 处故障 3D 世界坐标定位精准 (< 0.75 m)",
                    err_txt,
                ))
            else:
                results.append((
                    "FAIL",
                    "部分故障 3D 定位误差超标或未匹配",
                    f"max_err={max_err:.2f}m, {err_txt}",
                ))

            imgs_ok = len(defects) == 5
            img_info = []
            for d in defects:
                ip = d.get("image_path", "")
                if not ip or not os.path.isfile(ip):
                    imgs_ok = False
                    continue
                im = cv2.imread(ip)
                if im is None or im.shape[1] != 1280 or im.shape[0] != 480:
                    imgs_ok = False
                img_info.append(f"{os.path.basename(ip)}({0 if im is None else im.shape[1]}x{0 if im is None else im.shape[0]})")

            results.append((
                "PASS" if imgs_ok else "FAIL",
                "5 张 1280x480 左RGB+右红外双光并排特写图全部有效",
                ", ".join(img_info),
            ))

        # 6. 验证自动录制的 1280x720 四宫格 MP4 文件
        vpath = node.demo_video_path
        vid_ok = False
        vid_detail = f"path={vpath}"
        if vpath and os.path.isfile(vpath):
            size_mb = os.path.getsize(vpath) / (1024.0 * 1024.0)
            cap = cv2.VideoCapture(vpath)
            if cap.isOpened():
                vw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                vh = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                nframes = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
                cap.release()
                if vw == 1280 and vh == 720 and nframes >= 180 and size_mb < 25.0:
                    vid_ok = True
                vid_detail = f"{os.path.basename(vpath)} ({vw}x{vh}, frames={nframes}, size={size_mb:.2f} MB)"
        results.append((
            "PASS" if vid_ok else "FAIL",
            "自动录制 1280x720 四宫格高清演示 MP4 成功",
            vid_detail,
        ))

        # 7. 验证源-网-荷-储谐波/振荡致热背景正常运行（且巡检侧无越界电网反向控制）
        ok_bg = node.max_thd_seen >= 8.0 and node.max_aidc_mw >= 10.0 and len(node.cooling_events) == 0
        results.append((
            "PASS" if ok_bg else "FAIL",
            "源-网-荷-储谐波致热背景仿真与纯巡检边界校验成功",
            f"THD峰值={node.max_thd_seen:.2f}%, AIDC负荷峰值={node.max_aidc_mw:.2f} MW, 越界降温复核事件={len(node.cooling_events)}",
        ))

        print("\n=== P6 源网荷储双光巡检验收报告 ===")
        all_ok = True
        for st, title, detail in results:
            print(f"[{st}] {title}\n       {detail}")
            if st != "PASS":
                all_ok = False
        print("")
        if all_ok and len(results) == 7:
            print("恭喜！powerline_uav_inspection P6 源-网-荷-储双光巡检与分级告警系统 7/7 全部通过！")
            return 0
        print("仍有未通过项，请检查上方报告。")
        return 1
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
