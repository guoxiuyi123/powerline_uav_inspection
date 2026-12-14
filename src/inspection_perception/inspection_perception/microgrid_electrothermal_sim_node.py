#!/usr/bin/env python3
"""
源-网-荷-储微网一阶 Foster 电-热耦合仿真引擎节点 (microgrid_electrothermal_sim)。

功能说明：
1. 10 Hz 实时模拟新能源 (光伏 PV + 风电 Wind) 与 AI 数据中心 (AIDC) 脉冲负荷阶跃，
   并叠加换流器宽频谐波畸变率 THD(%) 模型。
2. 对园区关键电力电子设备与并网节点运行一阶 Foster 热网络微分方程：
     C_th * dT/dt = I_eq^2 * R * (1 + k_skin * THD^2) - (T - T_amb) / R_th
   实时发布 /microgrid/thermal_state (JSON) 驱动红外热像仪动态温度渲染。
3. 发布 /microgrid/telemetry (JSON) 包含实时 THD、AIDC 功率及各节点风险分，支持
   corridor_mission_runner 按电气风险动态排定巡检优先级。
4. 订阅 /valve_hall/protection_cmd，接收视觉识别触发的 APF 阻尼滤波、PCS 限功率、
   馈线转供与 AIDC 降载指令后，真实削减谐波与支路损耗，形成电-热-视觉双向降温闭环。
"""

import json
import math
import time
from typing import Dict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# 各热源一阶 Foster 热参数：(高热故障稳态目标°C, 保护生效后冷却稳态°C, 初始风险分)
SOURCE_SPECS: Dict[str, Dict[str, float]] = {
    "pcc_burn_hot": {"hot_c": 89.2, "cool_c": 52.0, "init_temp": 85.5, "risk": 96.5},
    "bess_pcs_hot": {"hot_c": 93.8, "cool_c": 54.0, "init_temp": 88.0, "risk": 91.2},
    "feeder_joint_hot": {"hot_c": 87.5, "cool_c": 51.0, "init_temp": 83.0, "risk": 88.4},
    "aidc_busbar_hot": {"hot_c": 91.6, "cool_c": 53.0, "init_temp": 86.5, "risk": 90.5},
    "bess_pcs_ok_l": {"hot_c": 42.2, "cool_c": 41.0, "init_temp": 42.0, "risk": 10.0},
    "bess_pcs_ok_r": {"hot_c": 41.8, "cool_c": 41.0, "init_temp": 41.8, "risk": 10.0},
    "aidc_led_cold": {"hot_c": 42.0, "cool_c": 41.0, "init_temp": 42.0, "risk": 35.0},
}

ACTION_TO_NODE: Dict[str, str] = {
    "LIMIT_PCS_DISCHARGE_30PCT": "bess_pcs_hot",
    "ACTIVATE_APF_DAMPING": "pcc_burn_hot",
    "REROUTE_FEEDER_LOAD": "feeder_joint_hot",
    "SHED_AIDC_NONCRITICAL_LOAD": "aidc_busbar_hot",
}


class MicrogridElectrothermalSimNode(Node):
    """10 Hz 微网谐波演化与一阶 Foster 热网络双向闭环仿真节点。"""

    def __init__(self) -> None:
        super().__init__("microgrid_electrothermal_sim")

        self.declare_parameter("ambient_temp_c", 26.5)
        self.declare_parameter("tau_heat_sec", 1.8)
        self.declare_parameter("tau_cool_sec", 4.6)

        self.ambient_c = float(self.get_parameter("ambient_temp_c").value)
        self.tau_heat = max(0.5, float(self.get_parameter("tau_heat_sec").value))
        self.tau_cool = max(1.0, float(self.get_parameter("tau_cool_sec").value))

        self.temps: Dict[str, float] = {k: v["init_temp"] for k, v in SOURCE_SPECS.items()}
        self.mitigated: Dict[str, bool] = {k: False for k in SOURCE_SPECS}
        self.apf_active: bool = False
        self.aidc_shed: bool = False

        self.mission_active: bool = False
        self.mission_start_mono: float = 0.0
        self.thd_pct: float = 2.6
        self.aidc_mw: float = 4.2
        self.pv_mw: float = 5.4
        self.wind_mw: float = 3.1
        self.osc_hz: float = 0.0
        self._last_tick = time.monotonic()

        self.create_subscription(String, "/mission/status", self._on_status, 10)
        self.create_subscription(String, "/valve_hall/protection_cmd", self._on_protection, 10)

        self.thermal_pub = self.create_publisher(String, "/microgrid/thermal_state", 10)
        self.telemetry_pub = self.create_publisher(String, "/microgrid/telemetry", 10)

        self.timer = self.create_timer(0.1, self._on_timer)
        self.get_logger().info(
            "microgrid_electrothermal_sim 已启动：10 Hz 求解 Foster 热网络与谐波 THD 双向闭环。"
        )

    def _on_status(self, msg: String) -> None:
        st = msg.data
        is_running = st not in ("", "IDLE", "COMPLETED") and not st.startswith("FAILED")
        if is_running and not self.mission_active:
            self.mission_active = True
            self.mission_start_mono = time.monotonic()
            # 每次重跑巡检复位未治理状态，完整演示“冲击升温 -> 治理降温”闭环
            self.apf_active = False
            self.aidc_shed = False
            for k in self.mitigated:
                self.mitigated[k] = False
        elif st in ("IDLE", "COMPLETED"):
            if st == "IDLE":
                self.mission_active = False

    def _on_protection(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        code = str(data.get("action_code", "")).strip()
        if code == "ACTIVATE_APF_DAMPING":
            self.apf_active = True
            self.mitigated["pcc_burn_hot"] = True
            self.get_logger().info("[电-热闭环] APF 有源滤波器已投入！电网 THD 将快速压降至 <= 3.1%。")
        elif code == "SHED_AIDC_NONCRITICAL_LOAD":
            self.aidc_shed = True
            self.mitigated["aidc_busbar_hot"] = True
            self.get_logger().info("[电-热闭环] AIDC 非关键算力负载已降载，配电铜排进入 Foster 冷却曲线。")
        elif code in ACTION_TO_NODE:
            node_name = ACTION_TO_NODE[code]
            self.mitigated[node_name] = True
            self.get_logger().info(f"[电-热闭环] 联动指令 {code} 生效 -> {node_name} 损耗削减，进入降温过程。")

    def _on_timer(self) -> None:
        now = time.monotonic()
        dt = max(0.01, min(0.3, now - self._last_tick))
        self._last_tick = now

        # 模拟新能源自然波动
        self.pv_mw = 5.4 + 0.35 * math.sin(now * 0.45)
        self.wind_mw = 3.1 + 0.25 * math.cos(now * 0.35)

        # AIDC GPU 脉冲阶跃 + 谐波/振荡演化
        elapsed = (now - self.mission_start_mono) if self.mission_active else 0.0
        if self.mission_active and elapsed >= 1.0:
            target_aidc = 7.4 if self.aidc_shed else (11.8 + 0.4 * math.sin(now * 1.4))
            if self.apf_active:
                target_thd = 3.05 + 0.12 * math.sin(now * 1.8)
                self.osc_hz = 0.0
            else:
                target_thd = 8.85 + 0.25 * math.sin(now * 2.1)
                self.osc_hz = 185.0
        else:
            target_aidc = 4.2
            target_thd = 2.65
            self.osc_hz = 0.0

        self.aidc_mw += (target_aidc - self.aidc_mw) * min(1.0, dt / 0.8)
        self.thd_pct += (target_thd - self.thd_pct) * min(1.0, dt / 1.1)

        # 一阶 Foster 热网络微分积分更新每个节点温度
        risk_scores: Dict[str, float] = {}
        for name, spec in SOURCE_SPECS.items():
            is_cool = self.mitigated.get(name, False)
            # 若全局 APF 投入，额外降低尚在高热中的谐波敏感设备 3~4°C 等效热应力
            harmonic_bonus = 0.0 if self.apf_active else max(0.0, (self.thd_pct - 3.5) * 0.65)
            if is_cool:
                t_steady = spec["cool_c"]
                tau = self.tau_cool
            else:
                t_steady = spec["hot_c"] + (harmonic_bonus * 0.3 if spec["hot_c"] > 65.0 else 0.0)
                tau = self.tau_heat

            t_cur = self.temps[name]
            t_next = t_cur + (t_steady - t_cur) * (1.0 - math.exp(-dt / tau))
            self.temps[name] = float(t_next)

            if is_cool:
                risk_scores[name] = round(max(15.0, t_next * 0.5), 1)
            else:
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
            "apf_active": self.apf_active,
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
