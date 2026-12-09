#!/usr/bin/env python3
"""
powerline_uav_inspection P4 第 4 阶段自动化验收脚本。

支持三个独立校验阶段（--phase）：
1. offline：配合 `p4_eval_and_yolo.launch.py mode:=offline detector:=opencv source_type:=synthetic use_rviz:=false`
   校验媒体流发布、3 类合成缺陷检测、/metrics/summary 指标完整性以及 /metrics/export_benchmark 导出报告。
2. yolo_adapter：在同时 source ~/ros2_ws 与 ~/powerline_uav_ws 的环境下独立运行（自动向 /yolo/detections_3d
   注入真实 yolo_msgs/msg/DetectionArray，校验 YAML 类别映射、未命中透传、归一化偏移及 3D 坐标转换）。
3. gazebo：配合 `p4_eval_and_yolo.launch.py mode:=gazebo detector:=opencv headless:=true use_rviz:=false`
   校验真实 Gazebo Harmonic RGB-D 仿真流下的 FPS / P50 / P95 端到端延迟统计与基准报告导出。
"""

import argparse
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

from inspection_interfaces.msg import DefectArray
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


class MetricsStreamVerifier(Node):
    """用于 offline 与 gazebo 阶段的端到端流与指标验收节点。"""

    def __init__(self, expected_mode: str, expected_detector: str) -> None:
        super().__init__("p4_metrics_verifier")
        self.expected_mode = expected_mode
        self.expected_detector = expected_detector

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.rgb_count: int = 0
        self.defect_msg_count: int = 0
        self.classes_seen = set()
        self.latest_summary: Optional[Dict] = None

        self.create_subscription(Image, "/camera/rgb/image_raw", self._on_rgb, sensor_qos)
        self.create_subscription(DefectArray, "/inspection/defects", self._on_defects, 10)
        self.create_subscription(String, "/metrics/summary", self._on_summary, 10)
        self.export_cli = self.create_client(Trigger, "/metrics/export_benchmark")

    def _on_rgb(self, _msg: Image) -> None:
        self.rgb_count += 1

    def _on_defects(self, msg: DefectArray) -> None:
        self.defect_msg_count += 1
        for d in msg.defects:
            if d.defect_type:
                self.classes_seen.add(d.defect_type)

    def _on_summary(self, msg: String) -> None:
        try:
            self.latest_summary = json.loads(msg.data)
        except json.JSONDecodeError:
            pass


def _verify_offline_or_gazebo(phase: str) -> int:
    rclpy.init()
    node = MetricsStreamVerifier(expected_mode=phase, expected_detector="opencv")
    results: List[Tuple[str, str, str]] = []

    try:
        print(f"=== powerline_uav_inspection P4 ({phase} 阶段) 自动化验收开始 ===")
        deadline = time.monotonic() + (35.0 if phase == "gazebo" else 18.0)
        # 持续采集至少若干帧指标窗口
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            snap = node.latest_summary or {}
            lat_samples = snap.get("latency_ms", {}).get("samples", 0)
            if (
                node.rgb_count >= 15
                and node.defect_msg_count >= 10
                and lat_samples >= 8
                and snap.get("camera_fps", 0.0) > 0.5
            ):
                if phase == "offline" and len(node.classes_seen) < 3:
                    continue
                if snap.get("uptime_sec", 0.0) >= (4.0 if phase == "offline" else 6.0):
                    break

        # 1. 验证相机与检测话题活跃
        if phase == "offline":
            ok_stream = (
                node.rgb_count >= 15
                and node.defect_msg_count >= 10
                and {"bird_nest", "foreign_object", "insulator_defect"}.issubset(node.classes_seen)
            )
            results.append((
                "PASS" if ok_stream else "FAIL",
                "离线媒体流发布与 3 类合成缺陷检测正常",
                f"rgb_frames={node.rgb_count}, defect_msgs={node.defect_msg_count}, classes={sorted(node.classes_seen)}",
            ))
        else:
            ok_stream = node.rgb_count >= 10 and node.defect_msg_count >= 8
            results.append((
                "PASS" if ok_stream else "FAIL",
                "Gazebo 仿真 RGB 流与检测消息流转正常",
                f"rgb_frames={node.rgb_count}, defect_msgs={node.defect_msg_count}, classes={sorted(node.classes_seen)}",
            ))

        # 2. 验证 /metrics/summary 指标完整有效
        snap = node.latest_summary or {}
        lat = snap.get("latency_ms", {})
        ok_metrics = (
            snap.get("mode") == phase
            and snap.get("camera_fps", 0.0) > 1.0
            and snap.get("detector_fps", 0.0) > 1.0
            and lat.get("samples", 0) >= 5
            and lat.get("p50_ms", -1.0) >= 0.0
            and lat.get("p95_ms", -1.0) >= lat.get("p50_ms", 0.0)
        )
        results.append((
            "PASS" if ok_metrics else "FAIL",
            "/metrics/summary 实时输出 FPS、丢帧率与延迟分位数",
            f"camera_fps={snap.get('camera_fps')}, detector_fps={snap.get('detector_fps')}, "
            f"drop_pct={snap.get('drop_rate_pct')}%, latency={lat}",
        ))

        # 3. 验证 /metrics/export_benchmark 导出 JSON & Markdown 报告
        export_ok = False
        export_detail = "服务不可用"
        if node.export_cli.wait_for_service(timeout_sec=5.0):
            fut = node.export_cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            resp = fut.result()
            if resp and resp.success:
                json_path = resp.message
                md_path = json_path.replace("benchmark_report.json", "benchmark_report.md")
                if os.path.isfile(json_path) and os.path.isfile(md_path):
                    with open(json_path, "r", encoding="utf-8") as fj:
                        exported = json.load(fj)
                    if exported.get("mode") == phase and os.path.getsize(md_path) > 200:
                        export_ok = True
                        export_detail = f"json={json_path}, md_bytes={os.path.getsize(md_path)}"
            else:
                export_detail = getattr(resp, "message", "调用返回空")
        results.append((
            "PASS" if export_ok else "FAIL",
            "/metrics/export_benchmark 成功导出 JSON 与 Markdown 基准报告",
            export_detail,
        ))

        print(f"\n=== P4 ({phase}) 验收结果 ===")
        all_ok = True
        for st, title, detail in results:
            print(f"[{st}] {title}\n       {detail}")
            if st != "PASS":
                all_ok = False
        print("")
        return 0 if all_ok else 1
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


def _verify_yolo_adapter() -> int:
    try:
        from yolo_msgs.msg import Detection, DetectionArray
    except ImportError as exc:
        print(f"[FAIL] 当前环境未 source ~/ros2_ws/install/setup.bash，无法导入 yolo_msgs：{exc}")
        return 1

    rclpy.init()

    class YoloAdapterTester(Node):
        def __init__(self) -> None:
            super().__init__("p4_yolo_adapter_tester")
            self.received: Optional[DefectArray] = None
            self.pub = self.create_publisher(DetectionArray, "/yolo/detections_3d", 10)
            self.create_subscription(DefectArray, "/inspection/defects", self._on_out, 10)

        def _on_out(self, msg: DefectArray) -> None:
            self.received = msg

        def send_synthetic_yolo(self) -> None:
            arr = DetectionArray()
            arr.header.stamp = self.get_clock().now().to_msg()
            arr.header.frame_id = "camera_optical_frame"

            # 1. nest -> 应通过 YAML 映射为 bird_nest，且自带 3D 坐标
            d1 = Detection()
            d1.class_name = "nest"
            d1.score = 0.91
            d1.bbox.center.position.x = 320.0
            d1.bbox.center.position.y = 240.0
            d1.bbox.size.x = 80.0
            d1.bbox.size.y = 60.0
            d1.bbox3d.frame_id = "odom"
            d1.bbox3d.center.position.x = 0.10
            d1.bbox3d.center.position.y = 2.60
            d1.bbox3d.center.position.z = 7.45

            # 2. kite -> 应映射为 foreign_object，中心偏右偏下
            d2 = Detection()
            d2.class_name = "kite"
            d2.score = 0.84
            d2.bbox.center.position.x = 480.0
            d2.bbox.center.position.y = 360.0
            d2.bbox.size.x = 50.0
            d2.bbox.size.y = 50.0
            d2.bbox3d.frame_id = "odom"
            d2.bbox3d.center.position.x = 9.00
            d2.bbox3d.center.position.y = 2.60
            d2.bbox3d.center.position.z = 5.95

            # 3. person -> 未在映射表，应按 passthrough_unmapped=True 透传为 person
            d3 = Detection()
            d3.class_name = "person"
            d3.score = 0.77
            d3.bbox.center.position.x = 160.0
            d3.bbox.center.position.y = 120.0
            d3.bbox.size.x = 40.0
            d3.bbox.size.y = 90.0

            arr.detections = [d1, d2, d3]
            self.pub.publish(arr)

    tester = YoloAdapterTester()
    try:
        print("=== powerline_uav_inspection P4 (yolo_adapter 阶段) 自动化验收开始 ===")
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and tester.received is None:
            tester.send_synthetic_yolo()
            rclpy.spin_once(tester, timeout_sec=0.2)

        if tester.received is None:
            print("[FAIL] 未收到 yolo_defect_adapter 转发的 /inspection/defects 消息")
            return 1

        got = {d.defect_type: d for d in tester.received.defects}
        ok_map = (
            "bird_nest" in got
            and "foreign_object" in got
            and "person" in got
            and got["bird_nest"].detector_source == "yolo_ros"
            and got["bird_nest"].has_3d is True
            and math.isclose(got["bird_nest"].position_in_odom.y, 2.60, abs_tol=1e-3)
            and math.isclose(got["foreign_object"].bbox_cx_norm, 0.50, abs_tol=0.02)
            and math.isclose(got["foreign_object"].bbox_cy_norm, 0.50, abs_tol=0.02)
            and got["person"].has_3d is False
        )
        print(
            f"[{'PASS' if ok_map else 'FAIL'}] YAML 类别映射 + 未命中透传 + 归一化偏移 + 3D 坐标转发\n"
            f"       输出类别={list(got.keys())}, source={got.get('bird_nest').detector_source if 'bird_nest' in got else ''}, "
            f"kite_norm=({got['foreign_object'].bbox_cx_norm:.2f}, {got['foreign_object'].bbox_cy_norm:.2f})"
            if "foreign_object" in got else f"输出类别={list(got.keys())}"
        )
        return 0 if ok_map else 1
    finally:
        if rclpy.ok():
            tester.destroy_node()
            rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description="powerline_uav_inspection P4 自动化验收脚本")
    parser.add_argument(
        "--phase",
        choices=["offline", "yolo_adapter", "gazebo"],
        default="offline",
        help="选择要验收的阶段：offline | yolo_adapter | gazebo",
    )
    args = parser.parse_args()

    if args.phase == "yolo_adapter":
        return _verify_yolo_adapter()
    return _verify_offline_or_gazebo(args.phase)


if __name__ == "__main__":
    sys.exit(main())
