#!/usr/bin/env python3
"""
2 轴云台基于图像的视觉伺服节点 (gimbal_visual_servo / IBVS)。

功能说明：
1. 订阅 /inspection/defects (DefectArray) 获取目标在相机画面中的归一化偏心 (cx_norm, cy_norm)。
2. 订阅 /joint_states 实时读取当前云台实际偏航角与俯仰角作为增量控制起点。
3. 当偏心超出死区 (±5%) 时，计算增量调节步长并发布至 /gimbal/servo_target：
   - 目标偏右 (cx_norm > 0) -> 云台顺时针右转 (yaw 减小)
   - 目标偏下 (cy_norm > 0) -> 云台低头下俯 (pitch 增大)
4. 处于死区内则发布 /gimbal/servo_locked=True 锁定特写；目标丢失超时后平滑回中。
"""

import time
from typing import Optional

from geometry_msgs.msg import Vector3
from inspection_interfaces.msg import DefectArray, DefectDetection
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


def clamp(value: float, low: float, high: float) -> float:
    """将数值限制在 [low, high] 区间。"""
    return max(low, min(high, value))


class GimbalVisualServoNode(Node):
    """2 轴云台闭环视觉伺服 (IBVS) 节点。"""

    def __init__(self) -> None:
        super().__init__("gimbal_visual_servo")

        self.declare_parameter("kp_yaw", 0.25)
        self.declare_parameter("kp_pitch", 0.22)
        self.declare_parameter("deadband", 0.05)
        self.declare_parameter("max_step_yaw", 0.08)
        self.declare_parameter("max_step_pitch", 0.06)
        self.declare_parameter("lost_timeout_sec", 2.5)
        self.declare_parameter("priority_defect", "")

        self.actual_yaw: float = 0.0
        self.actual_pitch: float = 0.0
        self.last_target_t: Optional[float] = None
        self.is_locked: bool = False

        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, 10
        )
        self.create_subscription(
            DefectArray, "/inspection/defects", self._on_defects, 10
        )

        self.servo_pub = self.create_publisher(Vector3, "/gimbal/servo_target", 10)
        self.locked_pub = self.create_publisher(Bool, "/gimbal/servo_locked", 10)

        self.timer = self.create_timer(0.15, self._on_timer)
        self.get_logger().info(
            "gimbal_visual_servo (IBVS) 已启动：检测到缺陷将自动驱动云台居中锁定。"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        for idx, name in enumerate(msg.name):
            if idx >= len(msg.position):
                continue
            if name == "gimbal_yaw_joint":
                self.actual_yaw = float(msg.position[idx])
            elif name == "gimbal_pitch_joint":
                self.actual_pitch = float(msg.position[idx])

    def _select_target(self, defects) -> Optional[DefectDetection]:
        if not defects:
            return None
        prio = str(self.get_parameter("priority_defect").value).strip()
        if prio:
            for d in defects:
                if d.defect_type == prio:
                    return d
        return max(defects, key=lambda d: float(d.confidence))

    def _on_defects(self, msg: DefectArray) -> None:
        target = self._select_target(msg.defects)
        if target is None:
            return

        self.last_target_t = time.monotonic()
        deadband = float(self.get_parameter("deadband").value)
        kp_y = float(self.get_parameter("kp_yaw").value)
        kp_p = float(self.get_parameter("kp_pitch").value)
        max_dy = float(self.get_parameter("max_step_yaw").value)
        max_dp = float(self.get_parameter("max_step_pitch").value)

        cx = float(target.bbox_cx_norm)
        cy = float(target.bbox_cy_norm)

        if abs(cx) <= deadband and abs(cy) <= deadband:
            self.is_locked = True
            self.locked_pub.publish(Bool(data=True))
            return

        self.is_locked = False
        self.locked_pub.publish(Bool(data=False))

        dyaw = 0.0 if abs(cx) <= deadband else -clamp(kp_y * cx, -max_dy, max_dy)
        dpitch = 0.0 if abs(cy) <= deadband else clamp(kp_p * cy, -max_dp, max_dp)

        cmd = Vector3()
        cmd.x = clamp(self.actual_yaw + dyaw, -1.5708, 1.5708)
        cmd.y = clamp(self.actual_pitch + dpitch, -0.35, 1.25)
        cmd.z = 0.0
        self.servo_pub.publish(cmd)

    def _on_timer(self) -> None:
        """若长期丢失目标，则缓慢将云台归中。"""
        if self.last_target_t is None:
            return
        timeout = float(self.get_parameter("lost_timeout_sec").value)
        if time.monotonic() - self.last_target_t > timeout:
            self.is_locked = False
            self.locked_pub.publish(Bool(data=False))
            if abs(self.actual_yaw) > 0.03 or abs(self.actual_pitch) > 0.03:
                cmd = Vector3()
                cmd.x = self.actual_yaw * 0.75
                cmd.y = self.actual_pitch * 0.75
                self.servo_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GimbalVisualServoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
