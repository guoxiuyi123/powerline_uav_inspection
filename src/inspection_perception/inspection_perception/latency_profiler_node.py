#!/usr/bin/env python3
"""
端到端性能与延迟探针节点 (latency_profiler)。

功能说明：
1. 订阅 /camera/rgb/image_raw、/inspection/defects 与 /inspection/debug_image，
   实时测量相机输入 FPS、检测输出 FPS、Debug 图像 FPS 与流水线丢帧率 (%)。
2. 利用同一时间基准 (ROS Clock / use_sim_time) 计算端到端感知延迟：
   latency_ms = (当前节点时钟 - DefectArray.header.stamp) / 1e6，
   并统计滑动窗口内的均值、P50、P95 与最大值 (ms)。
3. 以 1 Hz 频率将 JSON 格式汇总指标发布到 /metrics/summary。
4. 提供 /metrics/export_benchmark (std_srvs/srv/Trigger) 服务，一键生成
   benchmark_report.json 与可读中文 benchmark_report.md 到 reports/ 目录。
"""

from collections import deque
from datetime import datetime
import json
import os
import time
from typing import Deque, Dict

from inspection_interfaces.msg import DefectArray
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _compute_fps(mono_times: Deque[float]) -> float:
    """根据滑动单调时间窗精确计算近期吞吐 FPS。"""
    if len(mono_times) < 2:
        return 0.0
    span = mono_times[-1] - mono_times[0]
    if span <= 1e-6:
        return 0.0
    return float((len(mono_times) - 1) / span)


class LatencyProfilerNode(Node):
    """感知链路实时 FPS、丢帧率与毫秒级端到端延迟探针节点。"""

    def __init__(self) -> None:
        super().__init__("latency_profiler")

        self.declare_parameter("rgb_topic", "/camera/rgb/image_raw")
        self.declare_parameter("defects_topic", "/inspection/defects")
        self.declare_parameter("debug_image_topic", "/inspection/debug_image")
        self.declare_parameter("window_size", 120)
        self.declare_parameter(
            "report_base_dir",
            "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/reports",
        )
        self.declare_parameter("mode_label", "gazebo")
        self.declare_parameter("detector_label", "opencv")

        self.window_size = max(10, int(self.get_parameter("window_size").value))
        self.report_base_dir = str(self.get_parameter("report_base_dir").value).strip()
        self.mode_label = str(self.get_parameter("mode_label").value).strip()
        self.detector_label = str(self.get_parameter("detector_label").value).strip()

        self.rgb_times: Deque[float] = deque(maxlen=self.window_size)
        self.det_times: Deque[float] = deque(maxlen=self.window_size)
        self.dbg_times: Deque[float] = deque(maxlen=self.window_size)
        self.latencies_ms: Deque[float] = deque(maxlen=self.window_size)

        self.total_rgb_frames: int = 0
        self.total_det_messages: int = 0
        self.total_dbg_frames: int = 0
        self.total_defect_instances: int = 0
        self.class_counts: Dict[str, int] = {}
        self.detector_sources: Dict[str, int] = {}
        self.start_mono: float = time.monotonic()

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(
            Image, str(self.get_parameter("rgb_topic").value), self._on_rgb, sensor_qos
        )
        self.create_subscription(
            DefectArray, str(self.get_parameter("defects_topic").value), self._on_defects, 10
        )
        self.create_subscription(
            Image, str(self.get_parameter("debug_image_topic").value), self._on_debug_image, 5
        )

        self.summary_pub = self.create_publisher(String, "/metrics/summary", 10)
        self.export_srv = self.create_service(
            Trigger, "/metrics/export_benchmark", self._on_export_benchmark
        )
        self.timer = self.create_timer(1.0, self._on_publish_summary)

        self.get_logger().info(
            f"latency_profiler 已就绪：mode={self.mode_label}, detector={self.detector_label}, "
            "服务 /metrics/export_benchmark 已注册。"
        )

    def _on_rgb(self, _msg: Image) -> None:
        self.rgb_times.append(time.monotonic())
        self.total_rgb_frames += 1

    def _on_debug_image(self, _msg: Image) -> None:
        self.dbg_times.append(time.monotonic())
        self.total_dbg_frames += 1

    def _on_defects(self, msg: DefectArray) -> None:
        now_mono = time.monotonic()
        self.det_times.append(now_mono)
        self.total_det_messages += 1

        now_ns = self.get_clock().now().nanoseconds
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp_ns > 0 and now_ns > 0:
            diff_ms = (now_ns - stamp_ns) / 1e6
            if 0.0 <= diff_ms <= 10000.0:
                self.latencies_ms.append(float(diff_ms))

        for d in msg.defects:
            self.total_defect_instances += 1
            dt = d.defect_type or "unknown"
            self.class_counts[dt] = self.class_counts.get(dt, 0) + 1
            src = d.detector_source or "unknown"
            self.detector_sources[src] = self.detector_sources.get(src, 0) + 1

    def _build_snapshot(self) -> Dict:
        """构建完整性能指标快照字典。"""
        cam_fps = _compute_fps(self.rgb_times)
        det_fps = _compute_fps(self.det_times)
        dbg_fps = _compute_fps(self.dbg_times)

        drop_rate = 0.0
        if self.total_rgb_frames > 0:
            drop_rate = max(
                0.0,
                (1.0 - min(1.0, float(self.total_det_messages) / float(self.total_rgb_frames))) * 100.0,
            )

        if self.latencies_ms:
            arr = np.array(list(self.latencies_ms), dtype=np.float64)
            lat_stats = {
                "samples": int(arr.size),
                "mean_ms": round(float(np.mean(arr)), 2),
                "p50_ms": round(float(np.percentile(arr, 50)), 2),
                "p95_ms": round(float(np.percentile(arr, 95)), 2),
                "max_ms": round(float(np.max(arr)), 2),
            }
        else:
            lat_stats = {
                "samples": 0,
                "mean_ms": 0.0,
                "p50_ms": 0.0,
                "p95_ms": 0.0,
                "max_ms": 0.0,
            }

        return {
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "uptime_sec": round(time.monotonic() - self.start_mono, 1),
            "mode": self.mode_label,
            "detector": self.detector_label,
            "camera_fps": round(cam_fps, 2),
            "detector_fps": round(det_fps, 2),
            "debug_fps": round(dbg_fps, 2),
            "total_rgb_frames": self.total_rgb_frames,
            "total_detector_msgs": self.total_det_messages,
            "total_debug_frames": self.total_dbg_frames,
            "drop_rate_pct": round(drop_rate, 2),
            "latency_ms": lat_stats,
            "total_defect_instances": self.total_defect_instances,
            "class_counts": dict(sorted(self.class_counts.items())),
            "detector_sources": dict(sorted(self.detector_sources.items())),
        }

    def _on_publish_summary(self) -> None:
        snap = self._build_snapshot()
        msg = String()
        msg.data = json.dumps(snap, ensure_ascii=False)
        self.summary_pub.publish(msg)

    def _on_export_benchmark(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        try:
            snap = self._build_snapshot()
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            run_dir = os.path.join(
                self.report_base_dir,
                f"benchmark_{ts}_{self.mode_label}_{self.detector_label}",
            )
            os.makedirs(run_dir, exist_ok=True)

            json_path = os.path.join(run_dir, "benchmark_report.json")
            md_path = os.path.join(run_dir, "benchmark_report.md")

            with open(json_path, "w", encoding="utf-8") as fj:
                json.dump(snap, fj, ensure_ascii=False, indent=2)

            lat = snap["latency_ms"]
            lines = [
                "# 输电线路巡检感知系统端到端性能与延迟基准报告",
                "",
                f"- **生成时间**：`{snap['timestamp']}`",
                f"- **运行模式**：`{snap['mode']}`",
                f"- **感知检测器**：`{snap['detector']}`",
                f"- **累计采样时长**：`{snap['uptime_sec']} s`",
                "",
                "## 1. 吞吐率与丢帧统计",
                "",
                "| 指标 | 实测数值 | 说明 |",
                "| :--- | :--- | :--- |",
                f"| **相机输入帧率 (Camera FPS)** | `{snap['camera_fps']} Hz` | `/camera/rgb/image_raw` 滑动窗口 |",
                f"| **检测输出帧率 (Detector FPS)** | `{snap['detector_fps']} Hz` | `/inspection/defects` 滑动窗口 |",
                f"| **可视化 Debug 帧率 (Debug FPS)** | `{snap['debug_fps']} Hz` | `/inspection/debug_image` 滑动窗口 |",
                f"| **累计输入 / 输出帧数** | `{snap['total_rgb_frames']} / {snap['total_detector_msgs']}` | - |",
                f"| **感知流水线丢帧率** | `{snap['drop_rate_pct']} %` | `1 - 输出帧数 / 输入帧数` |",
                "",
                "## 2. 端到端感知延迟 (毫秒)",
                "",
                "| 统计口径 | 延迟数值 (ms) | 采样帧数 |",
                "| :--- | :--- | :--- |",
                f"| **平均延迟 (Mean)** | `{lat['mean_ms']} ms` | `{lat['samples']}` |",
                f"| **中位延迟 (P50)** | `{lat['p50_ms']} ms` | `{lat['samples']}` |",
                f"| **95 分位延迟 (P95)** | `{lat['p95_ms']} ms` | `{lat['samples']}` |",
                f"| **峰值延迟 (Max)** | `{lat['max_ms']} ms` | `{lat['samples']}` |",
                "",
                "## 3. 缺陷类别检出汇总",
                "",
                f"- **检出来源分布**：`{json.dumps(snap['detector_sources'], ensure_ascii=False)}`",
                f"- **累计检出缺陷实例总数**：`{snap['total_defect_instances']}`",
                "",
                "| 缺陷类别 | 累计命中实例数 |",
                "| :--- | :--- |",
            ]
            if snap["class_counts"]:
                for k, cnt in snap["class_counts"].items():
                    lines.append(f"| `{k}` | `{cnt}` |")
            else:
                lines.append("| （暂无检出目标） | `0` |")

            with open(md_path, "w", encoding="utf-8") as fm:
                fm.write("\n".join(lines) + "\n")

            resp.success = True
            resp.message = json_path
            self.get_logger().info(f"已导出性能基准报告：{md_path}")
        except Exception as exc:
            resp.success = False
            resp.message = f"导出性能报告失败：{exc}"
            self.get_logger().error(resp.message)

        return resp


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LatencyProfilerNode()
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
