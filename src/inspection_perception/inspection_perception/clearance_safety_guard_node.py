#!/usr/bin/env python3
"""
高压安全净空避障与速度门控节点 (clearance_safety_guard)。

功能说明（工业级 Nav -> Safety Filter -> UAV 门控架构）：
1. 订阅 /camera/depth/image_raw 实时计算镜头前向中心区域到高压设施的最小净空距离。
2. 订阅 /uav/cmd_vel_nav（来自航点导航或手动控飞）并按三区安全策略过滤后发往 /uav/cmd_vel：
   - SAFE    (净空 >= caution_distance_m)：原样透传速度指令。
   - CAUTION (retreat <= 净空 < caution)：阻断正向接近 (linear.x > 0 截断为 0)，其余方向透传。
   - RETREAT (净空 < retreat_distance_m)：强制平滑后退 (linear.x = -retreat_speed) 并输出告警。
3. 发布 /safety/clearance (Float32) 与 /safety/alert (String)。
"""

import time
from typing import Optional

from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String


class ClearanceSafetyGuardNode(Node):
    """基于深度图的高压安全净空监测与速度门控节点。"""

    def __init__(self) -> None:
        super().__init__("clearance_safety_guard")

        self.declare_parameter("caution_distance_m", 2.8)
        self.declare_parameter("retreat_distance_m", 2.0)
        self.declare_parameter("retreat_speed", 0.6)
        self.declare_parameter("min_active_altitude_m", 1.25)
        self.declare_parameter("enabled", True)

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.bridge = CvBridge()
        self.min_clearance_m: float = 20.0
        self.has_depth: bool = False
        self.current_z: Optional[float] = None
        self.latest_nav_cmd: Twist = Twist()
        self.last_nav_time: Optional[float] = None
        self._last_warn_t: float = 0.0

        self.create_subscription(
            Image, "/camera/depth/image_raw", self._on_depth, sensor_qos
        )
        self.create_subscription(
            Odometry, "/uav/odom", self._on_odom, 10
        )
        self.create_subscription(
            Twist, "/uav/cmd_vel_nav", self._on_nav_cmd, 10
        )

        self.cmd_pub = self.create_publisher(Twist, "/uav/cmd_vel", 10)
        self.clearance_pub = self.create_publisher(Float32, "/safety/clearance", 10)
        self.alert_pub = self.create_publisher(String, "/safety/alert", 10)

        self.timer = self.create_timer(0.05, self._on_timer)
        self.get_logger().info(
            "clearance_safety_guard 已启动：门控 /uav/cmd_vel_nav -> /uav/cmd_vel。"
        )

    def _on_depth(self, msg: Image) -> None:
        """从深度图中心 50% ROI 提取第 5 百分位最小有效净空距离。"""
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough").astype(np.float32)
        if msg.encoding == "16UC1":
            depth = depth / 1000.0

        h, w = depth.shape[:2]
        roi = depth[h // 4 : (3 * h) // 4, w // 4 : (3 * w) // 4]
        valid = roi[np.isfinite(roi) & (roi > 0.22) & (roi < 24.5)]
        if valid.size > 20:
            self.min_clearance_m = float(np.percentile(valid, 5))
            self.has_depth = True
        else:
            self.min_clearance_m = 20.0

    def _on_odom(self, msg: Odometry) -> None:
        self.current_z = float(msg.pose.pose.position.z)

    def _on_nav_cmd(self, msg: Twist) -> None:
        self.latest_nav_cmd = msg
        self.last_nav_time = time.monotonic()

    def _on_timer(self) -> None:
        now = time.monotonic()
        caution_d = float(self.get_parameter("caution_distance_m").value)
        retreat_d = float(self.get_parameter("retreat_distance_m").value)
        retreat_v = float(self.get_parameter("retreat_speed").value)
        min_active_alt = float(self.get_parameter("min_active_altitude_m").value)
        enabled = bool(self.get_parameter("enabled").value)

        # 看门狗：超过 0.5 秒未收到上游速度指令则视为悬停零速
        nav_active = self.last_nav_time is not None and (now - self.last_nav_time) <= 0.5
        base_cmd = self.latest_nav_cmd if nav_active else Twist()

        out_cmd = Twist()
        alert_state = "SAFE"

        low_altitude_ground = (self.current_z is not None) and (self.current_z < min_active_alt)
        if not enabled or not self.has_depth or low_altitude_ground:
            out_cmd = base_cmd
        elif self.min_clearance_m < retreat_d:
            alert_state = "RETREAT"
            out_cmd.linear.x = -abs(retreat_v)
            out_cmd.linear.z = float(base_cmd.linear.z)
            if now - self._last_warn_t >= 1.5:
                self._last_warn_t = now
                self.get_logger().warn(
                    f"[高压安全退避] 净空 {self.min_clearance_m:.2f} m < 危险线 {retreat_d:.2f} m，强制后退！"
                )
        elif self.min_clearance_m < caution_d:
            alert_state = "CAUTION"
            out_cmd.linear.x = min(0.0, float(base_cmd.linear.x))
            out_cmd.linear.y = float(base_cmd.linear.y)
            out_cmd.linear.z = float(base_cmd.linear.z)
            out_cmd.angular.z = float(base_cmd.angular.z)
            if base_cmd.linear.x > 0.05 and (now - self._last_warn_t >= 1.5):
                self._last_warn_t = now
                self.get_logger().warn(
                    f"[高压净空警戒] 净空 {self.min_clearance_m:.2f} m < 警戒线 {caution_d:.2f} m，已阻断前飞！"
                )
        else:
            out_cmd = base_cmd

        self.cmd_pub.publish(out_cmd)
        self.clearance_pub.publish(Float32(data=float(self.min_clearance_m)))
        self.alert_pub.publish(String(data=alert_state))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ClearanceSafetyGuardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
