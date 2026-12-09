#!/usr/bin/env python3
"""
无人机 3D 航点飞行 Action 服务端 (uav_waypoint_server)。

功能说明：
1. 提供 /uav/fly_to_waypoint (inspection_interfaces/action/FlyToWaypoint3D) 动作服务。
2. 订阅 /uav/odom (nav_msgs/msg/Odometry) 获取无人机 3D 实时位姿。
3. 将世界系位置误差旋转至机体系，计算 (vx, vy, vz, yaw_rate) 并发布至 /uav/cmd_vel。
4. 实时发布 /uav/path 飞行 3D 轨迹与 /uav/waypoint_markers 航点可视化 Marker。
5. 使用 MultiThreadedExecutor + ReentrantCallbackGroup，保证里程计、执行循环与 Cancel 并发无阻塞。
"""

import math
import time

from geometry_msgs.msg import Point, PoseStamped, Twist
from inspection_interfaces.action import FlyToWaypoint3D
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """将四元数转换为偏航角 yaw（弧度）。"""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    """将角度归一化到 [-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    """将数值限制在 [low, high] 闭区间。"""
    return max(low, min(high, value))


class UavWaypointServer(Node):
    """3D 输电巡检航点飞行 Action 服务端节点。"""

    def __init__(self) -> None:
        super().__init__("uav_waypoint_server")

        self.declare_parameter("kp_xy", 1.1)
        self.declare_parameter("kp_z", 1.2)
        self.declare_parameter("kp_yaw", 1.6)
        self.declare_parameter("max_xy_speed", 1.8)
        self.declare_parameter("max_z_speed", 1.2)
        self.declare_parameter("max_yaw_rate", 1.0)
        self.declare_parameter("default_tolerance", 0.25)

        self.cb_group = ReentrantCallbackGroup()

        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_z = 0.0
        self.cur_yaw = 0.0
        self.has_odom = False

        # 3D 飞行轨迹缓存
        self.path_msg = Path()
        self.path_msg.header.frame_id = "odom"
        self._last_path_pt = None

        self.odom_sub = self.create_subscription(
            Odometry, "/uav/odom", self._on_odom, 10, callback_group=self.cb_group
        )
        self.cmd_pub = self.create_publisher(Twist, "/uav/cmd_vel", 10)
        self.path_pub = self.create_publisher(Path, "/uav/path", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/uav/waypoint_markers", 10)

        self._action_server = ActionServer(
            self,
            FlyToWaypoint3D,
            "/uav/fly_to_waypoint",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self.cb_group,
        )

        self.get_logger().info(
            "uav_waypoint_server 已启动：等待 /uav/fly_to_waypoint 3D 巡检航点目标..."
        )

    def _on_odom(self, msg: Odometry) -> None:
        """更新无人机 3D 位姿并累计航迹。"""
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.cur_x = float(p.x)
        self.cur_y = float(p.y)
        self.cur_z = float(p.z)
        self.cur_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.has_odom = True

        need_append = self._last_path_pt is None or (
            math.sqrt(
                (self.cur_x - self._last_path_pt[0]) ** 2
                + (self.cur_y - self._last_path_pt[1]) ** 2
                + (self.cur_z - self._last_path_pt[2]) ** 2
            )
            >= 0.12
        )
        if need_append:
            ps = PoseStamped()
            ps.header.stamp = msg.header.stamp
            ps.header.frame_id = "odom"
            ps.pose = msg.pose.pose
            self.path_msg.poses.append(ps)
            if len(self.path_msg.poses) > 800:
                self.path_msg.poses.pop(0)
            self._last_path_pt = (self.cur_x, self.cur_y, self.cur_z)
            self.path_msg.header.stamp = msg.header.stamp
            self.path_pub.publish(self.path_msg)

    def _goal_callback(self, goal_request: FlyToWaypoint3D.Goal) -> GoalResponse:
        if goal_request.target_z < 0.5:
            self.get_logger().warn(
                f"拒绝过低飞行高度 z={goal_request.target_z:.2f} m（安全下限 0.5 m）。"
            )
            return GoalResponse.REJECT
        self.get_logger().info(
            f"接收 3D 航点：({goal_request.target_x:.2f}, {goal_request.target_y:.2f}, {goal_request.target_z:.2f})"
        )
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        del goal_handle
        self.get_logger().info("收到取消飞行指令 (Cancel)，无人机将立即悬停。")
        return CancelResponse.ACCEPT

    def _hover_stop(self) -> None:
        """下发全零速度以悬停定高。"""
        if rclpy.ok():
            self.cmd_pub.publish(Twist())

    def _publish_marker(self, tx: float, ty: float, tz: float, state: str) -> None:
        """在 RViz2 发布 3D 航点球体与状态文字标签。"""
        now_msg = self.get_clock().now().to_msg()
        if state == "ACTIVE":
            color = (0.15, 0.95, 0.35, 0.9)
            tag = f"航点 ({tx:.1f},{ty:.1f},{tz:.1f}) [飞行中]"
        elif state == "SUCCEEDED":
            color = (0.2, 0.65, 1.0, 0.9)
            tag = f"航点 ({tx:.1f},{ty:.1f},{tz:.1f}) [已悬停]"
        else:
            color = (0.6, 0.6, 0.6, 0.7)
            tag = f"航点 ({tx:.1f},{ty:.1f},{tz:.1f}) [{state}]"

        sphere = Marker()
        sphere.header.frame_id = "odom"
        sphere.header.stamp = now_msg
        sphere.ns = "uav_waypoint"
        sphere.id = 1
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = tx
        sphere.pose.position.y = ty
        sphere.pose.position.z = tz
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = 0.35
        sphere.scale.y = 0.35
        sphere.scale.z = 0.35
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = color

        txt = Marker()
        txt.header = sphere.header
        txt.ns = "uav_waypoint"
        txt.id = 2
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = tx
        txt.pose.position.y = ty
        txt.pose.position.z = tz + 0.45
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.24
        txt.color.r = 1.0
        txt.color.g = 1.0
        txt.color.b = 1.0
        txt.color.a = 0.95
        txt.text = tag

        self.marker_pub.publish(MarkerArray(markers=[sphere, txt]))

    def _execute_callback(self, goal_handle) -> FlyToWaypoint3D.Result:
        goal = goal_handle.request
        tx = float(goal.target_x)
        ty = float(goal.target_y)
        tz = float(goal.target_z)
        tol = float(goal.position_tolerance)
        if tol <= 0.0:
            tol = float(self.get_parameter("default_tolerance").value)

        start_t = time.monotonic()
        last_fb_t = 0.0
        result = FlyToWaypoint3D.Result()

        wait_deadline = time.monotonic() + 3.0
        while not self.has_odom and time.monotonic() < wait_deadline and rclpy.ok():
            time.sleep(0.05)

        if not self.has_odom:
            self._publish_marker(tx, ty, tz, "ABORTED")
            goal_handle.abort()
            result.success = False
            result.final_distance = -1.0
            result.elapsed_sec = time.monotonic() - start_t
            result.message = "未收到 /uav/odom 里程计消息，无法起飞。"
            return result

        self._publish_marker(tx, ty, tz, "ACTIVE")

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self._hover_stop()
                self._publish_marker(tx, ty, tz, "CANCELED")
                goal_handle.canceled()
                dist = math.sqrt(
                    (tx - self.cur_x) ** 2 + (ty - self.cur_y) ** 2 + (tz - self.cur_z) ** 2
                )
                result.success = False
                result.final_distance = dist
                result.elapsed_sec = time.monotonic() - start_t
                result.message = f"飞行已取消并悬停，距目标 {dist:.2f} m。"
                return result

            dx = tx - self.cur_x
            dy = ty - self.cur_y
            dz = tz - self.cur_z
            dist_3d = math.sqrt(dx * dx + dy * dy + dz * dz)
            dist_xy = math.hypot(dx, dy)
            elapsed = time.monotonic() - start_t

            if goal.use_target_yaw:
                desired_yaw = float(goal.target_yaw)
            elif dist_xy > 0.4:
                desired_yaw = math.atan2(dy, dx)
            else:
                desired_yaw = self.cur_yaw

            yaw_err = normalize_angle(desired_yaw - self.cur_yaw)
            yaw_ok = (not goal.use_target_yaw) or (abs(yaw_err) <= 0.12)

            if dist_3d <= tol and yaw_ok:
                self._hover_stop()
                self._publish_marker(tx, ty, tz, "SUCCEEDED")
                goal_handle.succeed()
                result.success = True
                result.final_distance = dist_3d
                result.elapsed_sec = elapsed
                result.message = f"已平稳悬停于航点 ({tx:.2f}, {ty:.2f}, {tz:.2f})，误差 {dist_3d:.3f} m。"
                self.get_logger().info(result.message)
                return result

            # 将世界系水平位置误差通过 R(-cur_yaw) 旋转至无人机机体系
            cos_y = math.cos(self.cur_yaw)
            sin_y = math.sin(self.cur_yaw)
            ex_body = cos_y * dx + sin_y * dy
            ey_body = -sin_y * dx + cos_y * dy

            kp_xy = float(self.get_parameter("kp_xy").value)
            kp_z = float(self.get_parameter("kp_z").value)
            kp_yaw = float(self.get_parameter("kp_yaw").value)
            max_xy = float(self.get_parameter("max_xy_speed").value)
            max_z = float(self.get_parameter("max_z_speed").value)
            max_w = float(self.get_parameter("max_yaw_rate").value)

            vx = kp_xy * ex_body
            vy = kp_xy * ey_body
            v_norm = math.hypot(vx, vy)
            if v_norm > max_xy and v_norm > 1e-6:
                scale = max_xy / v_norm
                vx *= scale
                vy *= scale

            twist = Twist()
            twist.linear.x = float(vx)
            twist.linear.y = float(vy)
            twist.linear.z = float(clamp(kp_z * dz, -max_z, max_z))
            twist.angular.z = float(clamp(kp_yaw * yaw_err, -max_w, max_w))
            self.cmd_pub.publish(twist)

            now_mono = time.monotonic()
            if now_mono - last_fb_t >= 0.2:
                fb = FlyToWaypoint3D.Feedback()
                fb.distance_remaining = dist_3d
                fb.current_position = Point(x=self.cur_x, y=self.cur_y, z=self.cur_z)
                fb.elapsed_sec = elapsed
                goal_handle.publish_feedback(fb)
                last_fb_t = now_mono

            time.sleep(0.1)

        self._hover_stop()
        goal_handle.abort()
        result.success = False
        result.message = "节点退出，飞行中止。"
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UavWaypointServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._hover_stop()
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
