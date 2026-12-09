#!/usr/bin/env python3
"""
powerline_uav_inspection P1 第 1 阶段自动化验收脚本。

使用前请先启动 P1 仿真：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    ros2 launch inspection_bringup p1_uav_corridor.launch.py headless:=true use_rviz:=false

然后在另一个终端运行本脚本：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p1.py"
"""

import math
import sys
import time
from typing import Dict

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped
from inspection_interfaces.action import FlyToWaypoint3D
from inspection_interfaces.srv import SetGimbalAngle
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
import tf2_geometry_msgs  # noqa: F401
from tf2_ros import Buffer, TransformException, TransformListener


class P1Verifier(Node):
    """P1 输电走廊无人机与云台底座验收节点。"""

    def __init__(self) -> None:
        super().__init__("p1_verifier")
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.clock_count = 0
        self.rgb_count = 0
        self.depth_count = 0
        self.info_count = 0
        self.joint_positions: Dict[str, float] = {}
        self.fb_count = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Clock, "/clock", self._on_clock, sensor_qos)
        self.create_subscription(Image, "/camera/rgb/image_raw", self._on_rgb, sensor_qos)
        self.create_subscription(Image, "/camera/depth/image_raw", self._on_depth, sensor_qos)
        self.create_subscription(CameraInfo, "/camera/rgb/camera_info", self._on_info, sensor_qos)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)

        self.gimbal_cli = self.create_client(SetGimbalAngle, "/gimbal/set_angle")
        self.uav_cli = ActionClient(self, FlyToWaypoint3D, "/uav/fly_to_waypoint")

    def _on_clock(self, msg: Clock) -> None:
        del msg
        self.clock_count += 1

    def _on_rgb(self, msg: Image) -> None:
        del msg
        self.rgb_count += 1

    def _on_depth(self, msg: Image) -> None:
        del msg
        self.depth_count += 1

    def _on_info(self, msg: CameraInfo) -> None:
        del msg
        self.info_count += 1

    def _on_js(self, msg: JointState) -> None:
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.joint_positions[name] = float(msg.position[i])

    def _on_fb(self, fb) -> None:
        del fb
        self.fb_count += 1


def main() -> int:
    rclpy.init()
    node = P1Verifier()
    results = []

    try:
        print("=== powerline_uav_inspection P1 自动验收开始 ===")
        print("[1/4] 正在等待 Gazebo 时钟与云台 RGB-D 传感器数据流 (最多 15 秒)...")
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (
                node.clock_count > 0
                and node.rgb_count > 0
                and node.depth_count > 0
                and node.info_count > 0
                and "gimbal_yaw_joint" in node.joint_positions
            ):
                break

        if (
            node.clock_count > 0
            and node.rgb_count > 0
            and node.depth_count > 0
            and node.info_count > 0
        ):
            results.append((
                "PASS",
                "Gazebo 时钟与 RGB-D 传感器桥接正常",
                f"/clock={node.clock_count}, rgb={node.rgb_count}, depth={node.depth_count}, info={node.info_count}",
            ))
        else:
            results.append((
                "FAIL",
                "Gazebo 桥接流不完整",
                f"clock={node.clock_count}, rgb={node.rgb_count}, depth={node.depth_count}, info={node.info_count}",
            ))

        # 2. 检查 6 级动态 TF 树
        print("[2/4] 正在验证 6 级动态云台 TF 树 (odom -> camera_optical_frame)...")
        tf_deadline = time.monotonic() + 5.0
        while time.monotonic() < tf_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.tf_buffer.can_transform("odom", "camera_optical_frame", rclpy.time.Time()):
                break

        pt_opt = PointStamped()
        pt_opt.header.frame_id = "camera_optical_frame"
        pt_opt.header.stamp = rclpy.time.Time().to_msg()
        pt_opt.point.z = 2.0
        try:
            pt_cam = node.tf_buffer.transform(pt_opt, "camera_link")
            pt_odom = node.tf_buffer.transform(pt_opt, "odom")
            err = math.sqrt((pt_cam.point.x - 2.0) ** 2 + pt_cam.point.y ** 2 + pt_cam.point.z ** 2)
            if err < 1e-3:
                results.append((
                    "PASS",
                    "6 级动态云台 TF 树贯通且光学变换准确",
                    f"optical(0,0,2) -> camera_link({pt_cam.point.x:.2f},{pt_cam.point.y:.2f},{pt_cam.point.z:.2f}) -> odom({pt_odom.point.x:.2f},{pt_odom.point.y:.2f},{pt_odom.point.z:.2f})",
                ))
            else:
                results.append(("FAIL", "光学坐标系变换误差过大", f"err={err:.4f}"))
        except TransformException as ex:
            results.append(("FAIL", "TF2 查询失败", str(ex)))

        # 3. 验证 2 轴云台服务与真实物理转动
        print("[3/4] 正在测试 2 轴云台服务 (/gimbal/set_angle -> yaw=0.40, pitch=0.35)...")
        if not node.gimbal_cli.wait_for_service(timeout_sec=5.0):
            results.append(("FAIL", "/gimbal/set_angle 服务不可用", ""))
        else:
            f = node.gimbal_cli.call_async(SetGimbalAngle.Request(yaw_rad=0.40, pitch_rad=0.35))
            rclpy.spin_until_future_complete(node, f, timeout_sec=5.0)
            wait_g = time.monotonic() + 2.5
            while time.monotonic() < wait_g:
                rclpy.spin_once(node, timeout_sec=0.05)

            act_y = node.joint_positions.get("gimbal_yaw_joint", -99.0)
            act_p = node.joint_positions.get("gimbal_pitch_joint", -99.0)
            if abs(act_y - 0.40) < 0.08 and abs(act_p - 0.35) < 0.08:
                results.append((
                    "PASS",
                    "2 轴云台控制服务与物理关节到位正常",
                    f"实测关节角 yaw={act_y:.3f} rad, pitch={act_p:.3f} rad",
                ))
            else:
                results.append((
                    "FAIL",
                    "云台关节未按预期到位",
                    f"实测 yaw={act_y:.3f}, pitch={act_p:.3f}（目标 0.40, 0.35）",
                ))
            # 测试完成后恢复云台归中
            f_zero = node.gimbal_cli.call_async(SetGimbalAngle.Request(yaw_rad=0.0, pitch_rad=0.0))
            rclpy.spin_until_future_complete(node, f_zero, timeout_sec=3.0)

        # 4. 验证 3D 航点飞行 Action
        print("[4/4] 正在测试 3D 航点飞行 Action (/uav/fly_to_waypoint -> (-2.5, 2.6, 8.0))...")
        if not node.uav_cli.wait_for_server(timeout_sec=5.0):
            results.append(("FAIL", "/uav/fly_to_waypoint 动作服务不可用", ""))
        else:
            goal = FlyToWaypoint3D.Goal(
                target_x=-2.5,
                target_y=2.6,
                target_z=8.0,
                target_yaw=0.0,
                use_target_yaw=True,
                position_tolerance=0.25,
            )
            node.fb_count = 0
            send_f = node.uav_cli.send_goal_async(goal, feedback_callback=node._on_fb)
            rclpy.spin_until_future_complete(node, send_f, timeout_sec=5.0)
            gh = send_f.result()
            if gh is None or not gh.accepted:
                results.append(("FAIL", "3D 航点目标被拒绝", ""))
            else:
                res_f = gh.get_result_async()
                rclpy.spin_until_future_complete(node, res_f, timeout_sec=15.0)
                wrapped = res_f.result()
                if (
                    wrapped is not None
                    and wrapped.status == GoalStatus.STATUS_SUCCEEDED
                    and wrapped.result.success
                    and node.fb_count >= 3
                ):
                    results.append((
                        "PASS",
                        "3D 航点巡飞 Action 与平稳悬停正常",
                        f"收到 {node.fb_count} 次 Feedback，最终 3D 误差 {wrapped.result.final_distance:.3f} m",
                    ))
                else:
                    results.append((
                        "FAIL",
                        "3D 航点飞行未正常抵达",
                        f"status={getattr(wrapped, 'status', None)}, fb_count={node.fb_count}",
                    ))

        print("\n=== P1 验收报告 ===")
        all_ok = True
        for st, title, detail in results:
            print(f"[{st}] {title}\n       {detail}")
            if st != "PASS":
                all_ok = False
        print("")
        if all_ok and len(results) == 4:
            print("恭喜！powerline_uav_inspection 第 1 阶段 (P1) 所有验收项全部通过！")
            return 0
        print("仍有未通过项，请检查上方日志输出。")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
