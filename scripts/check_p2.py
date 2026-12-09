#!/usr/bin/env python3
"""
powerline_uav_inspection P2 第 2 阶段自动化验收脚本。

使用前请先启动 P2 系统：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    ros2 launch inspection_bringup p2_servo_safety.launch.py headless:=true use_rviz:=false

然后在另一个终端运行：
    source /opt/ros/jazzy/setup.bash
    source ~/powerline_uav_ws/install/setup.bash
    python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p2.py"
"""

import sys
import time
from typing import Optional

from geometry_msgs.msg import Twist
from inspection_interfaces.msg import DefectArray, DefectDetection
from inspection_interfaces.srv import SetGimbalAngle
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool


class P2Verifier(Node):
    """P2 RGB-D 缺陷检测、云台视觉伺服与安全净空门控验收节点。"""

    def __init__(self) -> None:
        super().__init__("p2_verifier")
        self.latest_defects: Optional[DefectArray] = None
        self.latest_clearance: Optional[float] = None
        self.latest_alert: str = ""
        self.latest_cmd_out: Optional[Twist] = None
        self.latest_odom: Optional[Odometry] = None
        self.servo_locked: bool = False
        self.debug_img_count: int = 0

        self.nav_cmd_pub = self.create_publisher(Twist, "/uav/cmd_vel_nav", 10)
        self.create_subscription(DefectArray, "/inspection/defects", self._on_defects, 10)
        self.create_subscription(Float32, "/safety/clearance", self._on_clearance, 10)
        self.create_subscription(String, "/safety/alert", self._on_alert, 10)
        self.create_subscription(Twist, "/uav/cmd_vel", self._on_cmd_out, 10)
        self.create_subscription(Odometry, "/uav/odom", self._on_odom, 10)
        self.create_subscription(Bool, "/gimbal/servo_locked", self._on_locked, 10)
        self.create_subscription(Image, "/inspection/debug_image", self._on_dbg, 5)

        self.gimbal_angle_cli = self.create_client(SetGimbalAngle, "/gimbal/set_angle")
        self.servo_enable_cli = self.create_client(SetBool, "/gimbal/set_servo_enabled")

    def _on_defects(self, msg: DefectArray) -> None:
        self.latest_defects = msg

    def _on_clearance(self, msg: Float32) -> None:
        self.latest_clearance = float(msg.data)

    def _on_alert(self, msg: String) -> None:
        self.latest_alert = str(msg.data)

    def _on_cmd_out(self, msg: Twist) -> None:
        self.latest_cmd_out = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _on_locked(self, msg: Bool) -> None:
        self.servo_locked = bool(msg.data)

    def _on_dbg(self, msg: Image) -> None:
        del msg
        self.debug_img_count += 1


def find_defect(arr: Optional[DefectArray], dtype: str) -> Optional[DefectDetection]:
    if arr is None:
        return None
    for d in arr.defects:
        if d.defect_type == dtype:
            return d
    return None


def spin_for(node: Node, sec: float) -> None:
    end_t = time.monotonic() + sec
    while time.monotonic() < end_t:
        rclpy.spin_once(node, timeout_sec=0.05)


def main() -> int:
    rclpy.init()
    node = P2Verifier()
    results = []

    try:
        print("=== powerline_uav_inspection P2 自动验收开始 ===")
        print("[1/4] 正在等待 3D 缺陷检测结果 (bird_nest) 与调试画面 (最多 15 秒)...")
        deadline = time.monotonic() + 15.0
        bird = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            bird = find_defect(node.latest_defects, "bird_nest")
            if bird is not None and bird.has_3d and node.latest_clearance is not None and node.debug_img_count >= 3:
                break

        if bird is not None and bird.has_3d:
            p = bird.position_in_odom
            in_box = (-0.8 <= p.x <= 0.8) and (2.0 <= p.y <= 3.2) and (6.8 <= p.z <= 8.1)
            if in_box:
                results.append((
                    "PASS",
                    "RGB-D 多类缺陷 2D+3D 定位准确",
                    f"检出 bird_nest: 距离={bird.distance_m:.2f}m, odom=({p.x:.2f}, {p.y:.2f}, {p.z:.2f})",
                ))
            else:
                results.append((
                    "FAIL",
                    "bird_nest 3D 坐标超出预期范围",
                    f"odom=({p.x:.2f}, {p.y:.2f}, {p.z:.2f})",
                ))
        else:
            results.append(("FAIL", "未检测到带 3D 坐标的 bird_nest", ""))

        # 2. 云台视觉伺服 (IBVS) 闭环验证
        print("[2/4] 正在测试 2 轴云台视觉伺服 (故意打偏云台 -> 开启伺服自动居中)...")
        if not node.gimbal_angle_cli.wait_for_service(timeout_sec=5.0) or not node.servo_enable_cli.wait_for_service(timeout_sec=5.0):
            results.append(("FAIL", "云台控制服务不可用", ""))
        else:
            f_off = node.gimbal_angle_cli.call_async(SetGimbalAngle.Request(yaw_rad=0.25, pitch_rad=-0.15))
            rclpy.spin_until_future_complete(node, f_off, timeout_sec=5.0)
            spin_for(node, 1.5)
            d_off = find_defect(node.latest_defects, "bird_nest")
            off_err = (abs(d_off.bbox_cx_norm), abs(d_off.bbox_cy_norm)) if d_off else (0.0, 0.0)

            f_on = node.servo_enable_cli.call_async(SetBool.Request(data=True))
            rclpy.spin_until_future_complete(node, f_on, timeout_sec=5.0)

            conv_deadline = time.monotonic() + 6.0
            converged = False
            final_err = (9.9, 9.9)
            while time.monotonic() < conv_deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                d_now = find_defect(node.latest_defects, "bird_nest")
                if d_now is not None:
                    final_err = (abs(d_now.bbox_cx_norm), abs(d_now.bbox_cy_norm))
                    if (final_err[0] < 0.12 and final_err[1] < 0.12) or node.servo_locked:
                        converged = True
                        break

            if converged and (off_err[0] > 0.12 or off_err[1] > 0.12):
                results.append((
                    "PASS",
                    "2 轴云台视觉伺服 (IBVS) 自动居中收敛正常",
                    f"打偏后误差=({off_err[0]:.2f},{off_err[1]:.2f}) -> 伺服收敛至 ({final_err[0]:.2f},{final_err[1]:.2f}), locked={node.servo_locked}",
                ))
            else:
                results.append((
                    "FAIL",
                    "云台视觉伺服未能按预期打偏并收敛",
                    f"off_err={off_err}, final_err={final_err}, locked={node.servo_locked}",
                ))

        # 3. 高压安全净空门控与自动退避验证
        print("[3/4] 正在测试高压安全净空门控 (以 1.5 m/s 逼近 1 号铁塔，验证阻断/退避保护)...")
        init_clr = node.latest_clearance if node.latest_clearance is not None else -1.0
        saw_protection = False
        saw_blocked_or_retreat_cmd = False

        fwd = Twist()
        fwd.linear.x = 1.5
        drive_deadline = time.monotonic() + 6.0
        while time.monotonic() < drive_deadline:
            node.nav_cmd_pub.publish(fwd)
            rclpy.spin_once(node, timeout_sec=0.08)
            if node.latest_alert in {"CAUTION", "RETREAT"}:
                saw_protection = True
                if node.latest_cmd_out is not None and node.latest_cmd_out.linear.x <= 0.05:
                    saw_blocked_or_retreat_cmd = True
                    break

        node.nav_cmd_pub.publish(Twist())
        spin_for(node, 0.4)
        uav_x = node.latest_odom.pose.pose.position.x if node.latest_odom else 0.0

        if init_clr > 3.0 and saw_protection and saw_blocked_or_retreat_cmd and uav_x < -1.0:
            results.append((
                "PASS",
                "高压安全净空门控与退避保护触发正常",
                f"初始净空={init_clr:.2f}m -> 触发状态={node.latest_alert}, 当前净空={node.latest_clearance:.2f}m, 输出vx={node.latest_cmd_out.linear.x:.2f}, uav_x={uav_x:.2f}m",
            ))
        else:
            results.append((
                "FAIL",
                "安全净空门控未触发",
                f"init_clr={init_clr:.2f}, alert={node.latest_alert}, blocked={saw_blocked_or_retreat_cmd}, uav_x={uav_x:.2f}",
            ))

        # 4. 调试图像 HUD 校验
        print("[4/4] 正在校验 /inspection/debug_image HUD 出流...")
        if node.debug_img_count >= 5:
            results.append((
                "PASS",
                "带十字准星与净空 HUD 的调试图像发布正常",
                f"累计接收 {node.debug_img_count} 帧 /inspection/debug_image",
            ))
        else:
            results.append(("FAIL", "/inspection/debug_image 帧数不足", f"count={node.debug_img_count}"))

        print("\n=== P2 验收报告 ===")
        all_ok = True
        for st, title, detail in results:
            print(f"[{st}] {title}\n       {detail}")
            if st != "PASS":
                all_ok = False
        print("")
        if all_ok and len(results) == 4:
            print("恭喜！powerline_uav_inspection 第 2 阶段 (P2) 所有验收项全部通过！")
            return 0
        print("仍有未通过项，请检查上方输出。")
        return 1
    finally:
        node.nav_cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
