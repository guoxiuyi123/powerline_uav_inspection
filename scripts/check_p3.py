#!/usr/bin/env python3
"""
powerline_uav_inspection P3 第 3 阶段自动化验收脚本。

使用前请先启动 P3 系统：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    ros2 launch inspection_bringup p3_full_patrol.launch.py headless:=true use_rviz:=false

然后在另一个终端运行：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p3.py"
"""

import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

# 场景 3 处缺陷真值坐标
GROUND_TRUTH = {
    "bird_nest": (0.0, 2.6, 7.45),
    "foreign_object": (9.0, 2.6, 5.95),
    "insulator_defect": (18.0, -2.6, 6.65),
}


class P3Verifier(Node):
    """P3 全走廊自主巡检与 3D 去重报告验收节点。"""

    def __init__(self) -> None:
        super().__init__("p3_verifier")
        self.mission_status: str = ""
        self.report_json_path: str = ""

        self.create_subscription(String, "/mission/status", self._on_status, 10)
        self.create_subscription(String, "/mission/last_report_json", self._on_report, 10)

        self.start_cli = self.create_client(Trigger, "/mission/start_patrol")
        self.reset_cli = self.create_client(Trigger, "/mapping/reset_map")

    def _on_status(self, msg: String) -> None:
        if msg.data != self.mission_status:
            self.mission_status = msg.data
            print(f"  [状态更新] {self.mission_status}")

    def _on_report(self, msg: String) -> None:
        self.report_json_path = msg.data


def main() -> int:
    rclpy.init()
    node = P3Verifier()
    results = []

    try:
        print("=== powerline_uav_inspection P3 全走廊自主巡检验收开始 ===")
        if not node.start_cli.wait_for_service(timeout_sec=10.0):
            print("[FAIL] /mission/start_patrol 服务不可用")
            return 1

        # 先清空可能残留的旧地图，确保从零开始统计
        if node.reset_cli.wait_for_service(timeout_sec=3.0):
            fr = node.reset_cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, fr, timeout_sec=3.0)

        print("[1/4] 正在触发 /mission/start_patrol 启动全走廊 6 段安全航线自主巡检...")
        fs = node.start_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, fs, timeout_sec=5.0)
        resp = fs.result()
        if resp is None or not resp.success:
            print(f"[FAIL] 无法启动自主巡检：{getattr(resp, 'message', '')}")
            return 1

        deadline = time.monotonic() + 95.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.mission_status == "COMPLETED" and node.report_json_path:
                break
            if node.mission_status.startswith("FAILED"):
                break

        json_path = node.report_json_path
        md_path = json_path.replace("report.json", "inspection_report.md") if json_path else ""

        if node.mission_status == "COMPLETED" and json_path and os.path.isfile(json_path) and os.path.isfile(md_path):
            results.append((
                "PASS",
                "全走廊自主巡检完成并成功导出 JSON/Markdown 报告",
                f"报告目录: {os.path.dirname(json_path)}",
            ))
        else:
            results.append((
                "FAIL",
                "自主巡检未顺利完成或未导出报告",
                f"status={node.mission_status}, json={json_path}",
            ))

        if os.path.isfile(json_path):
            with open(json_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            defects = data.get("defects", [])
            types_found = {d["defect_type"] for d in defects}

            # 2. 验证 3 类缺陷去重数量恰好为 3
            if len(defects) == 3 and types_found == set(GROUND_TRUTH.keys()):
                results.append((
                    "PASS",
                    "3D 空间聚类去重精准（3 处缺陷零漏检、零重复）",
                    f"检出类别: {sorted(types_found)}, 各命中帧数: {[d['hits'] for d in defects]}",
                ))
            else:
                results.append((
                    "FAIL",
                    "缺陷去重数量或类别与预期不符",
                    f"总数={len(defects)}, 类别={sorted(types_found)}",
                ))

            # 3. 校验每处缺陷 3D 世界坐标误差 < 0.85 m
            max_err = 0.0
            err_details = []
            for d in defects:
                dt = d["defect_type"]
                if dt in GROUND_TRUTH:
                    gx, gy, gz = GROUND_TRUTH[dt]
                    p = d["position_in_odom"]
                    err = math.sqrt((p["x"] - gx) ** 2 + (p["y"] - gy) ** 2 + (p["z"] - gz) ** 2)
                    max_err = max(max_err, err)
                    err_details.append(f"{dt}误差={err:.2f}m")

            if defects and len(err_details) == 3 and max_err < 0.85:
                results.append((
                    "PASS",
                    "全部 3 处缺陷 3D 世界坐标定位精准 (< 0.85 m)",
                    ", ".join(err_details),
                ))
            else:
                results.append((
                    "FAIL",
                    "部分缺陷 3D 定位误差超标或缺失",
                    f"max_err={max_err:.2f}m, details={err_details}",
                ))

            # 4. 校验每处缺陷最佳特写截图文件均存在且 > 5 KB
            imgs_ok = True
            img_sizes = []
            for d in defects:
                ip = d.get("image_path", "")
                if not ip or not os.path.isfile(ip) or os.path.getsize(ip) < 5120:
                    imgs_ok = False
                else:
                    img_sizes.append(f"{os.path.basename(ip)}({os.path.getsize(ip)//1024}KB)")
            if defects and imgs_ok:
                results.append((
                    "PASS",
                    "最佳居中特写截图全部保存成功",
                    ", ".join(img_sizes),
                ))
            else:
                results.append(("FAIL", "特写截图缺失或异常", str(img_sizes)))

        print("\n=== P3 验收报告 ===")
        all_ok = True
        for st, title, detail in results:
            print(f"[{st}] {title}\n       {detail}")
            if st != "PASS":
                all_ok = False
        print("")
        if all_ok and len(results) == 4:
            print("恭喜！powerline_uav_inspection 第 3 阶段 (P3) 所有验收项全部通过！")
            return 0
        print("仍有未通过项，请检查上方报告。")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
