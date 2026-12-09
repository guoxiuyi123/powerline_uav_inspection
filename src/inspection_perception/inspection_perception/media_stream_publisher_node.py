#!/usr/bin/env python3
"""
通用航拍媒体流回放发布节点 (media_stream_publisher)。

功能说明：
1. 支持三种数据源：
   - synthetic：开箱即用合成输电铁塔/导线/绝缘子航拍测试流（含 3 类周期摆动缺陷），保证零外部素材可跑通评测；
   - video：通过 OpenCV 读取本地 .mp4 / .avi / .mov 等输电航拍视频文件，支持循环重播；
   - images：扫描本地图片文件夹（如 CPLID 数据集），按文件名排序逐帧回放。
2. 以 SensorDataQoS (BEST_EFFORT, VOLATILE) 发布同步时间戳的 /camera/rgb/image_raw 与 /camera/rgb/camera_info，
   无缝对接 downstream 的缺陷检测器、yolo_ros 与端到端延迟探针。
"""

import math
import os
from pathlib import Path
from typing import List, Optional

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


class MediaStreamPublisherNode(Node):
    """离线输电航拍视频/图片集/合成测试流发布节点。"""

    def __init__(self) -> None:
        super().__init__("media_stream_publisher")

        self.declare_parameter("source_type", "synthetic")
        self.declare_parameter("source_path", "")
        self.declare_parameter("publish_hz", 15.0)
        self.declare_parameter("loop", True)
        self.declare_parameter("frame_width", 640)
        self.declare_parameter("frame_height", 480)
        self.declare_parameter("rgb_topic", "/camera/rgb/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/rgb/camera_info")
        self.declare_parameter("optical_frame", "camera_optical_frame")

        self.source_type = str(self.get_parameter("source_type").value).strip().lower()
        self.source_path = str(self.get_parameter("source_path").value).strip()
        self.publish_hz = max(1.0, float(self.get_parameter("publish_hz").value))
        self.loop = bool(self.get_parameter("loop").value)
        self.frame_width = max(160, int(self.get_parameter("frame_width").value))
        self.frame_height = max(120, int(self.get_parameter("frame_height").value))
        self.optical_frame = str(self.get_parameter("optical_frame").value).strip()

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.rgb_pub = self.create_publisher(
            Image, str(self.get_parameter("rgb_topic").value), sensor_qos
        )
        self.info_pub = self.create_publisher(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), sensor_qos
        )

        self.video_cap: Optional[cv2.VideoCapture] = None
        self.image_files: List[Path] = []
        self.image_index: int = 0
        self.frame_counter: int = 0
        self.finished: bool = False

        self._init_media_source()
        period = 1.0 / self.publish_hz
        self.timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f"media_stream_publisher 已启动：mode={self.source_type}, hz={self.publish_hz:.1f}, "
            f"size={self.frame_width}x{self.frame_height}, loop={self.loop}"
        )

    def _init_media_source(self) -> None:
        """初始化媒体源，路径无效时安全回退 synthetic 模式避免崩溃。"""
        if self.source_type == "video":
            if not self.source_path or not os.path.isfile(self.source_path):
                self.get_logger().error(
                    f"视频文件不存在：'{self.source_path}'，已安全回退为 synthetic 合成输电测试流。"
                )
                self.source_type = "synthetic"
                return
            cap = cv2.VideoCapture(self.source_path)
            if not cap.isOpened():
                self.get_logger().error(
                    f"无法打开视频文件：'{self.source_path}'，已安全回退为 synthetic 合成输电测试流。"
                )
                cap.release()
                self.source_type = "synthetic"
                return
            self.video_cap = cap
            self.get_logger().info(f"已加载输电航拍视频：{self.source_path}")

        elif self.source_type == "images":
            dir_path = Path(self.source_path)
            if not self.source_path or not dir_path.is_dir():
                self.get_logger().error(
                    f"图片目录不存在：'{self.source_path}'，已安全回退为 synthetic 合成输电测试流。"
                )
                self.source_type = "synthetic"
                return
            files = sorted(
                p for p in dir_path.iterdir()
                if p.is_file() and p.suffix.lower() in IMAGE_EXTENSIONS
            )
            if not files:
                self.get_logger().error(
                    f"目录中未找到有效图片 ({sorted(IMAGE_EXTENSIONS)})：'{self.source_path}'，已安全回退为 synthetic。"
                )
                self.source_type = "synthetic"
                return
            self.image_files = files
            self.get_logger().info(f"已加载图片目录：{self.source_path}（共 {len(files)} 张）")

        elif self.source_type != "synthetic":
            self.get_logger().warn(
                f"未知 source_type='{self.source_type}'，已自动切换为 synthetic 模式。"
            )
            self.source_type = "synthetic"

    def _render_synthetic_frame(self) -> np.ndarray:
        """
        生成 640x480 合成输电线路航拍测试画面。

        画面包含天空/地面背景、输电铁塔桁架、横担、三相导线与 3 类符合 DEFECT_SPECS HSV 区间的目标色块，
        并加入轻微正弦周期偏移，以模拟无人机空中悬停/巡检微动。
        """
        w, h = self.frame_width, self.frame_height
        img = np.zeros((h, w, 3), dtype=np.uint8)

        # 上半天蓝色天空、下半草地植被背景（避免饱和色干扰 HSV 缺陷分割）
        horizon = int(h * 0.45)
        img[:horizon, :] = (210, 185, 155)
        img[horizon:, :] = (85, 115, 85)

        t = self.frame_counter * 0.12
        dx = int(round(18.0 * math.sin(t)))
        dy = int(round(8.0 * math.cos(t * 0.7)))

        # 铁塔主干与横担（中性灰，低饱和度）
        tower_cx = w // 2 + dx // 2
        cv2.line(img, (tower_cx - 45, h - 10), (tower_cx - 12, int(h * 0.16)), (130, 130, 135), 4)
        cv2.line(img, (tower_cx + 45, h - 10), (tower_cx + 12, int(h * 0.16)), (130, 130, 135), 4)
        arm_y = int(h * 0.34) + dy // 2
        cv2.rectangle(img, (tower_cx - 170, arm_y - 8), (tower_cx + 170, arm_y + 8), (125, 125, 130), -1)

        # 三相导线（深灰曲线）
        wire_y = int(h * 0.52) + dy // 2
        cv2.line(img, (0, wire_y - 35), (w, wire_y - 15), (70, 70, 75), 3)
        cv2.line(img, (0, wire_y + 20), (w, wire_y + 35), (70, 70, 75), 3)

        # 1) 横担橙棕色鸟巢 (bird_nest: H in [9, 22]) -> BGR 约 (25, 125, 225) (H≈14)
        nest_cx = max(40, min(w - 40, tower_cx - 115 + dx))
        nest_cy = max(40, min(h - 40, arm_y - 18 + dy))
        cv2.ellipse(img, (nest_cx, nest_cy), (26, 18), 0, 0, 360, (25, 125, 225), -1)

        # 2) 导线红色飘挂异物 (foreign_object: H in [0, 8] or [170, 180]) -> BGR (25, 25, 235)
        fo_cx = max(40, min(w - 40, w // 2 + 25 + dx))
        fo_cy = max(40, min(h - 40, wire_y + 26 + dy))
        cv2.rectangle(img, (fo_cx - 18, fo_cy - 22), (fo_cx + 18, fo_cy + 22), (25, 25, 235), -1)

        # 3) 绝缘子黄色破损异常环 (insulator_defect: H in [23, 38]) -> BGR (25, 225, 235) (H≈28)
        ins_cx = max(40, min(w - 40, tower_cx + 125 + dx))
        ins_cy = max(40, min(h - 40, arm_y + 28 + dy))
        cv2.circle(img, (ins_cx, ins_cy), 20, (25, 225, 235), -1)

        cv2.putText(
            img,
            f"SYNTHETIC POWERLINE STREAM #{self.frame_counter:05d}",
            (12, h - 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (240, 240, 240),
            1,
            cv2.LINE_AA,
        )
        return img

    def _read_next_frame(self) -> Optional[np.ndarray]:
        """读取下一帧图像，必要时按 loop 设置重播。"""
        if self.finished:
            return None

        if self.source_type == "synthetic":
            return self._render_synthetic_frame()

        if self.source_type == "video" and self.video_cap is not None:
            ok, frame = self.video_cap.read()
            if not ok:
                if self.loop:
                    self.video_cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    ok, frame = self.video_cap.read()
                if not ok:
                    self.finished = True
                    self.get_logger().info("视频流已播放完毕（loop=False），停止继续发布。")
                    return None
            if frame.shape[1] != self.frame_width or frame.shape[0] != self.frame_height:
                frame = cv2.resize(frame, (self.frame_width, self.frame_height))
            return frame

        if self.source_type == "images" and self.image_files:
            if self.image_index >= len(self.image_files):
                if self.loop:
                    self.image_index = 0
                else:
                    self.finished = True
                    self.get_logger().info("图片集已回放完毕（loop=False），停止继续发布。")
                    return None
            img_path = self.image_files[self.image_index]
            self.image_index += 1
            frame = cv2.imread(str(img_path))
            if frame is None:
                self.get_logger().warn(f"跳过无法解码的图片：{img_path}")
                return None
            if frame.shape[1] != self.frame_width or frame.shape[0] != self.frame_height:
                frame = cv2.resize(frame, (self.frame_width, self.frame_height))
            return frame

        return None

    def _build_camera_info(self, stamp_msg, w: int, h: int) -> CameraInfo:
        """构建标准针孔 CameraInfo 消息（60° 水平视场角对应焦距约 554.25 px @ 640px）。"""
        info = CameraInfo()
        info.header.stamp = stamp_msg
        info.header.frame_id = self.optical_frame
        info.width = int(w)
        info.height = int(h)
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]

        fx = 554.25 * (float(w) / 640.0)
        fy = fx
        cx = float(w) / 2.0
        cy = float(h) / 2.0

        info.k = [
            fx, 0.0, cx,
            0.0, fy, cy,
            0.0, 0.0, 1.0,
        ]
        info.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ]
        info.p = [
            fx, 0.0, cx, 0.0,
            0.0, fy, cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return info

    def _on_timer(self) -> None:
        frame = self._read_next_frame()
        if frame is None:
            return

        stamp = self.get_clock().now().to_msg()
        h, w = frame.shape[:2]

        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.optical_frame

        info_msg = self._build_camera_info(stamp, w, h)
        self.rgb_pub.publish(img_msg)
        self.info_pub.publish(info_msg)
        self.frame_counter += 1

    def close(self) -> None:
        if self.video_cap is not None:
            self.video_cap.release()
            self.video_cap = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MediaStreamPublisherNode()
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
