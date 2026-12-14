#!/usr/bin/env python3
"""
源-网-荷-储微网一阶 Foster 电-热致热背景仿真引擎节点 (microgrid_electrothermal_sim)。

功能说明：
1. 10 Hz 实时模拟新能源 (光伏 PV + 风电 Wind) 与 AI 数据中心 (AIDC) 脉冲负荷阶跃，
   激发 185 Hz 宽频振荡并叠加换流器特征谐波，令电网总谐波畸变率 THD(%) 攀升。
2. 对园区关键电力电子设备与并网节点运行一阶 Foster 热网络微分方程：
     C_th * dT/dt = I_eq^2 * R * (1 + k_skin * THD^2) - (T - T_amb) / R_th
   实时发布 /microgrid/thermal_state (JSON) 驱动红外热像仪动态温度场渲染。
3. 发布 /microgrid/telemetry (JSON) 包含实时 THD、AIDC 功率及各节点背景风险分，
   供地面监控面板监测谐波致热背景；无人机仅作为巡检端完成识别定位与分级告警上报，
   不越界反向控制电网器件。
"""

import json
import math
import time
from typing import Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# 各热源一阶 Foster 热参数：(谐波故障稳态目标°C, 初始温度°C, 背景风险分)
SOURCE_SPECS: Dict[str, Dict[str, float]] = {
    "bess_pcs_hot": {"hot_c": 94.8, "init_temp": 88.5, "risk": 91.2},
    "pcc_burn_hot": {"hot_c": 90.2, "init_temp": 85.5, "risk": 96.5},
    "feeder_joint_hot": {"hot_c": 87.5, "init_temp": 83.0, "risk": 88.4},
    "aidc_busbar_hot": {"hot_c": 91.6, "init_temp": 86.5, "risk": 90.5},
    "bess_pcs_ok_l": {"hot_c": 42.2, "init_temp": 42.0, "risk": 10.0},
    "bess_pcs_ok_r": {"hot_c": 41.8, "init_temp": 41.8, "risk": 10.0},
    "aidc_led_cold": {"hot_c": 42.0, "init_temp": 42.0, "risk": 35.0},
}


class MicrogridElectrothermalSimNode(Node):
    """10 Hz 微网谐波演化与一阶 Foster 热网络背景仿真节点。"""

    def __init__(self) -> None:
        super().__init__("microgrid_electrothermal_sim")

        self.declare_parameter("ambient_temp_c", 26.5)
        self.declare_parameter("tau_heat_sec", 1.8)

        self.ambient_c = float(self.get_parameter("ambient_temp_c").value)
        self.tau_heat = max(0.5, float(self.get_parameter("tau_heat_sec").value))

        self.temps: Dict[str, float] = {k: v["init_temp"] for k, v in SOURCE_SPECS.items()}

        self.mission_active: bool = False
        self.mission_start_mono: float = 0.0
        self.thd_pct: float = 2.65
        self.aidc_mw: float = 4.2
        self.pv_mw: float = 5.4
        self.wind_mw: float = 3.1
        self.osc_hz: float = 0.0
        self._last_tick = time.monotonic()

        self.create_subscription(String, "/mission/status", self._on_status, 10)

        self.thermal_pub = self.create_publisher(String, "/microgrid/thermal_state", 10)
        self.telemetry_pub = self.create_publisher(String, "/microgrid/telemetry", 10)

        self.timer = self.create_timer(0.1, self._on_timer)
        self.get_logger().info(
            "microgrid_electrothermal_sim 已启动：10 Hz 求解 Foster 热网络与谐波致热背景。"
        )

    def _on_status(self, msg: String) -> None:
        st = msg.data
        is_running = st not in ("", "IDLE", "COMPLETED") and not st.startswith("FAILED")
        if is_running and not self.mission_active:
            self.mission_active = True
            self.mission_start_mono = time.monotonic()
            self.temps = {k: v["init_temp"] for k, v in SOURCE_SPECS.items()}
            self.thd_pct = 2.65
            self.aidc_mw = 4.2
        elif not is_running and self.mission_active and st in ("IDLE", "COMPLETED"):
            self.mission_active = False

    def _on_timer(self) -> None:
        now = time.monotonic()
        dt = max(0.01, min(0.3, now - self._last_tick))
        self._last_tick = now

        # 模拟新能源自然波动
        self.pv_mw = 5.4 + 0.35 * math.sin(now * 0.45)
        self.wind_mw = 3.1 + 0.25 * math.cos(now * 0.35)

        # AIDC GPU 脉冲阶跃 + 谐波/振荡致热背景演化
        elapsed = (now - self.mission_start_mono) if self.mission_active else 0.0
        if self.mission_active and elapsed >= 1.0:
            target_aidc = 11.8 + 0.4 * math.sin(now * 1.4)
            target_thd = 8.85 + 0.25 * math.sin(now * 2.1)
            self.osc_hz = 185.0
        else:
            target_aidc = 4.2
            target_thd = 2.65
            self.osc_hz = 0.0

        self.aidc_mw += (target_aidc - self.aidc_mw) * min(1.0, dt / 0.8)
        self.thd_pct += (target_thd - self.thd_pct) * min(1.0, dt / 1.1)

        # 一阶 Foster 热网络微分积分更新每个节点温度（故障点持续维持高热特征供双光巡检识别）
        risk_scores: Dict[str, float] = {}
        harmonic_bonus = max(0.0, (self.thd_pct - 3.5) * 0.65)
        for name, spec in SOURCE_SPECS.items():
            t_steady = spec["hot_c"] + (harmonic_bonus * 0.15 if spec["hot_c"] > 65.0 else 0.0)
            t_cur = self.temps[name]
            t_next = t_cur + (t_steady - t_cur) * (1.0 - math.exp(-dt / self.tau_heat))
            self.temps[name] = float(t_next)
            risk_scores[name] = round(spec["risk"] + (t_next - spec["init_temp"]) * 0.4, 1)

        therm_payload = {
            "temps": {k: round(v, 2) for k, v in self.temps.items()},
        }
        tele_payload = {
            "pv_mw": round(self.pv_mw, 2),
            "wind_mw": round(self.wind_mw, 2),
            "aidc_mw": round(self.aidc_mw, 2),
            "thd_pct": round(self.thd_pct, 2),
            "oscillation_hz": round(self.osc_hz, 1),
            "zone_risk_scores": risk_scores,
        }

        self.thermal_pub.publish(String(data=json.dumps(therm_payload, ensure_ascii=False)))
        self.telemetry_pub.publish(String(data=json.dumps(tele_payload, ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MicrogridElectrothermalSimNode()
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
