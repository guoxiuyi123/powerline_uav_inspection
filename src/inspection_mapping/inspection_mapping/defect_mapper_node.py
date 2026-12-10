#!/usr/bin/env python3
"""
3D 缺陷空间聚类去重与图文巡检报告导出节点 (defect_mapper)。

功能说明：
1. 订阅 /inspection/defects (DefectArray) 与 /inspection/debug_image (Image)。
2. 对同类别且 3D 世界坐标距离 < cluster_radius_m 的检测结果做增量质心合并；
   累计命中 >= min_hits_to_confirm 帧后晋升为“已确认缺陷”，有效滤除单帧误检与重复计数。
3. 自动比较每帧 IBVS 居中度与置信度，持续保留并替换最佳特写抓拍图像。
4. 1 Hz 发布 /mapping/confirmed_defects (MarkerArray) 在 RViz2 中持久化标出缺陷编号牌。
5. 提供 /inspection/generate_report 服务导出结构化 report.json、图文 inspection_report.md 与特写 .png。
"""

from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from typing import Dict, List, Optional, Tuple

import cv2
from cv_bridge import CvBridge
from inspection_interfaces.msg import DefectArray, DefectDetection
from inspection_interfaces.srv import GenerateReport
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

DEFECT_COLORS: Dict[str, Tuple[float, float, float]] = {
    "foreign_object": (1.0, 0.15, 0.15),
    "bird_nest": (0.95, 0.50, 0.10),
    "insulator_defect": (1.0, 0.88, 0.10),
    "igbt_overheat": (0.95, 0.20, 0.90),
    "busbar_thermal_burn": (1.0, 0.40, 0.05),
    "submodule_fault_led": (1.0, 0.12, 0.12),
    "bess_pcs_overheat": (0.95, 0.20, 0.90),
    "pcc_terminal_burn": (1.0, 0.40, 0.05),
    "feeder_joint_overheat": (0.95, 0.20, 0.90),
    "aidc_busbar_overheat": (0.95, 0.20, 0.90),
    "aidc_fault_led": (1.0, 0.12, 0.12),
}

DEFECT_CN_NAMES: Dict[str, str] = {
    "foreign_object": "导线飘挂异物",
    "bird_nest": "塔头横担鸟巢",
    "insulator_defect": "破损绝缘子异常",
    "igbt_overheat": "IGBT功率模块隐性过热 (仅红外可见)",
    "busbar_thermal_burn": "直流母排端子烧蚀过热 (RGB-T双光确认)",
    "submodule_fault_led": "换流阀子模块旁路告警灯 (仅RGB可见)",
    "bess_pcs_overheat": "储能变流器(PCS)高频振荡隐性过热 (仅红外可见)",
    "pcc_terminal_burn": "并网节点(PCC)谐波接触烧蚀发热 (RGB-T双光确认)",
    "feeder_joint_overheat": "高空配网架空线路耐张接头过热 (仅红外可见)",
    "aidc_busbar_overheat": "AI数据中心配电铜排3次谐波集肤发热 (仅红外可见)",
    "aidc_fault_led": "AI数据中心配电柜故障告警红灯 (仅RGB可见)",
}


@dataclass
class DefectCluster:
    """单个聚类的 3D 电力缺陷记录。"""

    cluster_id: int
    defect_type: str
    detector_source: str
    x: float
    y: float
    z: float
    hits: int
    confirmed: bool
    max_confidence: float
    min_distance_m: float
    best_score: float
    best_image: Optional[np.ndarray]
    first_seen_iso: str
    last_seen_iso: str


class DefectMapperNode(Node):
    """3D 缺陷空间聚类去重与报告生成节点。"""

    def __init__(self) -> None:
        super().__init__("defect_mapper")

        self.declare_parameter("cluster_radius_m", 1.6)
        self.declare_parameter("min_hits_to_confirm", 3)
        self.declare_parameter("max_mapping_distance_m", 8.5)
        self.declare_parameter("report_title", "输电线路无人机自主巡检报告")
        self.declare_parameter(
            "report_base_dir",
            "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/reports",
        )

        self.bridge = CvBridge()
        self.clusters: List[DefectCluster] = []
        self._next_id: int = 1
        self.latest_debug_bgr: Optional[np.ndarray] = None

        self.create_subscription(
            DefectArray, "/inspection/defects", self._on_defects, 10
        )
        self.create_subscription(
            Image, "/inspection/debug_image", self._on_debug_image, 5
        )

        self.marker_pub = self.create_publisher(
            MarkerArray, "/mapping/confirmed_defects", 10
        )

        self.create_service(
            GenerateReport, "/inspection/generate_report", self._on_generate_report
        )
        self.create_service(Trigger, "/mapping/reset_map", self._on_reset_map)

        self.timer = self.create_timer(1.0, self._on_timer)
        self.get_logger().info(
            "defect_mapper 已启动：正在对 /inspection/defects 执行 3D 空间聚类去重。"
        )

    def _on_debug_image(self, msg: Image) -> None:
        self.latest_debug_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def _find_nearest_cluster(
        self, det: DefectDetection, radius: float
    ) -> Optional[DefectCluster]:
        p = det.position_in_odom
        best_c: Optional[DefectCluster] = None
        best_d = radius
        for c in self.clusters:
            if c.defect_type != det.defect_type:
                continue
            d = math.sqrt((c.x - p.x) ** 2 + (c.y - p.y) ** 2 + (c.z - p.z) ** 2)
            if d < best_d:
                best_d = d
                best_c = c
        return best_c

    def _on_defects(self, msg: DefectArray) -> None:
        radius = float(self.get_parameter("cluster_radius_m").value)
        min_hits = int(self.get_parameter("min_hits_to_confirm").value)
        max_dist = float(self.get_parameter("max_mapping_distance_m").value)
        now_iso = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

        for det in msg.defects:
            # 过滤无 3D 坐标或超出 RGB-D 有效精测范围的超远景目标，避免远距离角度噪点污染地图
            if not det.has_3d or det.distance_m <= 0.1 or det.distance_m > max_dist:
                continue

            p = det.position_in_odom
            # 居中度与置信度综合打分：目标越靠近画面中心且置信度越高，越适合保存作特写
            center_err = math.hypot(float(det.bbox_cx_norm), float(det.bbox_cy_norm))
            frame_score = max(0.0, 1.0 - min(1.0, center_err)) + 0.3 * float(det.confidence)

            cluster = self._find_nearest_cluster(det, radius)
            if cluster is None:
                c = DefectCluster(
                    cluster_id=self._next_id,
                    defect_type=det.defect_type,
                    detector_source=det.detector_source,
                    x=float(p.x),
                    y=float(p.y),
                    z=float(p.z),
                    hits=1,
                    confirmed=(min_hits <= 1),
                    max_confidence=float(det.confidence),
                    min_distance_m=float(det.distance_m),
                    best_score=frame_score if self.latest_debug_bgr is not None else -1.0,
                    best_image=self.latest_debug_bgr.copy() if self.latest_debug_bgr is not None else None,
                    first_seen_iso=now_iso,
                    last_seen_iso=now_iso,
                )
                self._next_id += 1
                self.clusters.append(c)
                if c.confirmed:
                    self.get_logger().info(
                        f"[新确认缺陷 #{c.cluster_id}] {c.defect_type} @ ({c.x:.2f}, {c.y:.2f}, {c.z:.2f})"
                    )
            else:
                # 滑动均值更新 3D 质心，使世界坐标随多帧观测不断收敛
                n = cluster.hits
                cluster.x = (cluster.x * n + float(p.x)) / (n + 1)
                cluster.y = (cluster.y * n + float(p.y)) / (n + 1)
                cluster.z = (cluster.z * n + float(p.z)) / (n + 1)
                cluster.hits += 1
                cluster.max_confidence = max(cluster.max_confidence, float(det.confidence))
                if det.distance_m > 0.1:
                    cluster.min_distance_m = min(cluster.min_distance_m, float(det.distance_m))
                cluster.last_seen_iso = now_iso

                if (
                    self.latest_debug_bgr is not None
                    and frame_score > cluster.best_score
                ):
                    cluster.best_score = frame_score
                    cluster.best_image = self.latest_debug_bgr.copy()

                if (not cluster.confirmed) and cluster.hits >= min_hits:
                    cluster.confirmed = True
                    self.get_logger().info(
                        f"[新确认缺陷 #{cluster.cluster_id}] {cluster.defect_type} "
                        f"(hits={cluster.hits}, odom=({cluster.x:.2f}, {cluster.y:.2f}, {cluster.z:.2f}))"
                    )

    def _on_timer(self) -> None:
        """每秒向 RViz2 发布持久化已确认缺陷 MarkerArray。"""
        arr = MarkerArray()
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        arr.markers.append(clear_m)

        now_msg = self.get_clock().now().to_msg()
        mid = 1
        for c in self.clusters:
            if not c.confirmed:
                continue
            r, g, b = DEFECT_COLORS.get(c.defect_type, (1.0, 0.3, 0.3))

            cube = Marker()
            cube.header.frame_id = "odom"
            cube.header.stamp = now_msg
            cube.ns = "confirmed_defects"
            cube.id = mid
            mid += 1
            cube.type = Marker.CUBE
            cube.action = Marker.ADD
            cube.pose.position.x = c.x
            cube.pose.position.y = c.y
            cube.pose.position.z = c.z
            cube.pose.orientation.w = 1.0
            cube.scale.x = 0.55
            cube.scale.y = 0.55
            cube.scale.z = 0.55
            cube.color.r, cube.color.g, cube.color.b = r, g, b
            cube.color.a = 0.85
            arr.markers.append(cube)

            txt = Marker()
            txt.header = cube.header
            txt.ns = "confirmed_defects"
            txt.id = mid
            mid += 1
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = c.x
            txt.pose.position.y = c.y
            txt.pose.position.z = c.z + 0.65
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.28
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 1.0, 1.0, 1.0
            txt.text = f"#{c.cluster_id} {c.defect_type} ({c.x:.1f},{c.y:.1f},{c.z:.1f})"
            arr.markers.append(txt)

        self.marker_pub.publish(arr)

    def _on_reset_map(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        del request
        self.clusters.clear()
        self._next_id = 1
        self._on_timer()
        response.success = True
        response.message = "已清空 3D 缺陷聚类地图。"
        return response

    def _on_generate_report(
        self, request: GenerateReport.Request, response: GenerateReport.Response
    ) -> GenerateReport.Response:
        base_dir = str(self.get_parameter("report_base_dir").value)
        report_title = str(self.get_parameter("report_title").value).strip() or "输电线路无人机自主巡检报告"
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        suffix = request.mission_name.strip().replace(" ", "_")
        dir_name = f"run_{ts}_{suffix}" if suffix else f"run_{ts}"
        out_dir = os.path.join(base_dir, dir_name)
        os.makedirs(out_dir, exist_ok=True)

        confirmed = [c for c in self.clusters if c.confirmed]
        json_records = []
        md_lines = [
            f"# {report_title} ({dir_name})",
            "",
            f"- **生成时间**：{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
            f"- **已确认缺陷总数**：`{len(confirmed)}` 处（空间聚类去重后）",
            "",
            "## 一、缺陷汇总清单",
            "",
            "| 编号 | 缺陷类型 | 中文说明 | 世界坐标 `odom (x, y, z)` (m) | 最近观测距 (m) | 确认帧数 | 最高置信度 |",
            "| :--- | :--- | :--- | :--- | :--- | :--- | :--- |",
        ]

        for idx, c in enumerate(confirmed, start=1):
            cn = DEFECT_CN_NAMES.get(c.defect_type, c.defect_type)
            img_name = f"defect_{idx}_{c.defect_type}.png"
            img_path = os.path.join(out_dir, img_name)
            has_img = False
            if c.best_image is not None:
                has_img = bool(cv2.imwrite(img_path, c.best_image))

            json_records.append({
                "id": idx,
                "cluster_id": c.cluster_id,
                "defect_type": c.defect_type,
                "defect_name_cn": cn,
                "detector_source": c.detector_source,
                "position_in_odom": {
                    "x": round(c.x, 3),
                    "y": round(c.y, 3),
                    "z": round(c.z, 3),
                },
                "min_distance_m": round(c.min_distance_m, 3),
                "hits": c.hits,
                "max_confidence": round(c.max_confidence, 3),
                "image_filename": img_name if has_img else "",
                "image_path": img_path if has_img else "",
                "first_seen": c.first_seen_iso,
                "last_seen": c.last_seen_iso,
            })

            md_lines.append(
                f"| #{idx} | `{c.defect_type}` | {cn} | "
                f"`({c.x:.2f}, {c.y:.2f}, {c.z:.2f})` | {c.min_distance_m:.2f} | "
                f"{c.hits} | {c.max_confidence:.2f} |"
            )

        md_lines.extend(["", "## 二、缺陷最佳居中特写抓拍", ""])
        for rec in json_records:
            p = rec["position_in_odom"]
            md_lines.extend([
                f"### 缺陷 #{rec['id']}：{rec['defect_name_cn']} (`{rec['defect_type']}`)",
                f"- **3D 世界坐标 (`odom`)**：`({p['x']:.2f}, {p['y']:.2f}, {p['z']:.2f})` m",
                f"- **检测来源**：`{rec['detector_source']}` | **命中帧数**：{rec['hits']} | **最高置信度**：{rec['max_confidence']:.2f}",
                "",
            ])
            if rec["image_filename"]:
                md_lines.extend([
                    f"![{rec['defect_type']}](./{rec['image_filename']})",
                    "",
                ])

        json_path = os.path.join(out_dir, "report.json")
        md_path = os.path.join(out_dir, "inspection_report.md")

        with open(json_path, "w", encoding="utf-8") as fj:
            json.dump(
                {
                    "run_id": dir_name,
                    "generated_at": datetime.now().isoformat(),
                    "confirmed_defect_count": len(json_records),
                    "defects": json_records,
                },
                fj,
                ensure_ascii=False,
                indent=2,
            )

        with open(md_path, "w", encoding="utf-8") as fm:
            fm.write("\n".join(md_lines) + "\n")

        response.success = True
        response.confirmed_defect_count = len(confirmed)
        response.report_md_path = md_path
        response.report_json_path = json_path
        response.message = f"巡检报告已导出：{md_path}（共 {len(confirmed)} 处去重缺陷）"
        self.get_logger().info(response.message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DefectMapperNode()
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
