#!/usr/bin/env python3
"""
2 轴云台角度控制与控制权仲裁节点 (gimbal_controller)。

功能说明（P1 + P2）：
1. 提供 /gimbal/set_angle (inspection_interfaces/srv/SetGimbalAngle) 手动角度控制服务；
   手动调用时自动接管控制权（将 servo_enabled 置为 False），防止伺服抢控。
2. 提供 /gimbal/set_servo_enabled (std_srvs/srv/SetBool) 服务，在线开启或关闭视觉伺服。
3. 订阅 /gimbal/servo_target (geometry_msgs/msg/Vector3)，仅在伺服开启时执行增量伺服指令。
4. 以 10 Hz 持续向 /gimbal/yaw_cmd 与 /gimbal/pitch_cmd 发送限位后的位置指令给 Gazebo。
"""

from geometry_msgs.msg import Vector3
from inspection_interfaces.srv import SetGimbalAngle
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import SetBool


def clamp(value: float, low: float, high: float) -> float:
    """将数值限制在 [low, high] 区间。"""
    return max(low, min(high, value))


class GimbalControllerNode(Node):
    """2 轴云台位置控制与手动/视觉伺服仲裁节点。"""

    def __init__(self) -> None:
        super().__init__("gimbal_controller")

        self.declare_parameter("yaw_min_rad", -1.5708)
        self.declare_parameter("yaw_max_rad", 1.5708)
        self.declare_parameter("pitch_min_rad", -0.35)
        self.declare_parameter("pitch_max_rad", 1.25)
        self.declare_parameter("servo_enabled_default", False)

        self.servo_enabled: bool = bool(
            self.get_parameter("servo_enabled_default").value
        )
        self.target_yaw: float = 0.0
        self.target_pitch: float = 0.0
        self.actual_yaw: float = 0.0
        self.actual_pitch: float = 0.0

        self.yaw_pub = self.create_publisher(Float64, "/gimbal/yaw_cmd", 10)
        self.pitch_pub = self.create_publisher(Float64, "/gimbal/pitch_cmd", 10)

        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, 10
        )
        self.create_subscription(
            Vector3, "/gimbal/servo_target", self._on_servo_target, 10
        )

        self.create_service(SetGimbalAngle, "/gimbal/set_angle", self._on_set_angle)
        self.create_service(
            SetBool, "/gimbal/set_servo_enabled", self._on_set_servo_enabled
        )

        self.timer = self.create_timer(0.1, self._on_timer)
        self.get_logger().info(
            f"gimbal_controller 已启动 | servo_enabled={self.servo_enabled}"
        )

    def _clamp_angles(self, yaw: float, pitch: float):
        ymin = float(self.get_parameter("yaw_min_rad").value)
        ymax = float(self.get_parameter("yaw_max_rad").value)
        pmin = float(self.get_parameter("pitch_min_rad").value)
        pmax = float(self.get_parameter("pitch_max_rad").value)
        return clamp(yaw, ymin, ymax), clamp(pitch, pmin, pmax)

    def _on_joint_states(self, msg: JointState) -> None:
        for idx, name in enumerate(msg.name):
            if idx >= len(msg.position):
                continue
            if name == "gimbal_yaw_joint":
                self.actual_yaw = float(msg.position[idx])
            elif name == "gimbal_pitch_joint":
                self.actual_pitch = float(msg.position[idx])

    def _on_servo_target(self, msg: Vector3) -> None:
        """仅当视觉伺服处于开启状态时采纳伺服目标角。"""
        if not self.servo_enabled:
            return
        self.target_yaw, self.target_pitch = self._clamp_angles(
            float(msg.x), float(msg.y)
        )

    def _on_set_servo_enabled(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        self.servo_enabled = bool(request.data)
        response.success = True
        state_str = "开启" if self.servo_enabled else "关闭"
        response.message = f"云台视觉伺服 (IBVS) 已{state_str}。"
        self.get_logger().info(response.message)
        return response

    def _on_set_angle(
        self, request: SetGimbalAngle.Request, response: SetGimbalAngle.Response
    ) -> SetGimbalAngle.Response:
        """手动指定云台角度并自动切回手动控制模式。"""
        self.servo_enabled = False
        applied_yaw, applied_pitch = self._clamp_angles(
            float(request.yaw_rad), float(request.pitch_rad)
        )

        self.target_yaw = applied_yaw
        self.target_pitch = applied_pitch

        self.yaw_pub.publish(Float64(data=applied_yaw))
        self.pitch_pub.publish(Float64(data=applied_pitch))

        response.success = True
        response.applied_yaw_rad = applied_yaw
        response.applied_pitch_rad = applied_pitch
        response.message = (
            f"手动云台接管成功（已暂停视觉伺服）：yaw={applied_yaw:.3f} rad, pitch={applied_pitch:.3f} rad"
        )
        self.get_logger().info(response.message)
        return response

    def _on_timer(self) -> None:
        self.yaw_pub.publish(Float64(data=self.target_yaw))
        self.pitch_pub.publish(Float64(data=self.target_pitch))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GimbalControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
