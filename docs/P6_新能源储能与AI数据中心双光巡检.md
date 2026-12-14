# 第 6 阶段 (P6-V2)：风-光-储-网-荷 (AI 数据中心) 电-热-视觉双向闭环双光巡检

> **场景定位**：本阶段将 P1~P5 构建的 RGB-T 双光感知、云台视觉伺服、动态 NBV 重规划与 3D 空间聚类底座升级并迁移至 **「风电+光伏（源）+ 电化学储能（储）+ AI 数据中心（荷）+ 配网并网枢纽（网）」一体化高保真园区**，构建了 **一阶 Foster 电-热耦合仿真 $\leftrightarrow$ 遥测风险动态调度 $\leftrightarrow$ 遮挡感知 NBV $\leftrightarrow$ 保护联动真实降温复核** 的完整双向闭环。

---

## 一、 场景电气背景：为什么“源-网-荷-储”易发谐波致热？

在高比例新能源与大功率智算中心并存的园区微网中，存在三类叠加诱因：

1. **高渗透电力电子开关谐波（源 + 储）**：风电变流器、光伏逆变器与储能双向变流器（PCS）高频开关工作会在交流侧注入高次特征谐波与宽频分量；
2. **脉冲式算力负载冲击（荷 - AIDC）**：AI 数据中心集群随训练/推理同步产生脉冲级功率阶跃变化（`4.2 MW -> 11.8 MW`），激发变流器控制环与线路阻抗耦合振荡（`185 Hz`），导致电网总谐波畸变率（THD）从 `2.65%` 飙升至 `~8.96%`，同时开关电源产生大量 3 次谐波在中线/配电铜排中叠加；
3. **三类核心物理致热机制**：
   - **集肤效应**：高频谐波电流向导线及配电铜排表层集中，有效截面减小、等效交流电阻飙升，导致总电流未超额定值却发生剧烈发热；
   - **接触电阻热恶化**：并网节点（PCC）油浸式变压器端子及高空架空线路耐张接头存在接触电阻，振荡电流反复冲击引起热胀氧化与早期烧蚀；
   - **储能高频平抑发热**：储能 PCS 频繁吞吐功率平抑电压波动，内部功率模块易出现局部热失控隐患。

---

## 二、 P6-V2 核心架构升级：电-热-视觉双向闭环

电气侧后台监测虽可发现母线 THD 或振荡告警，但**无法精准定位园区内具体哪一颗接头、哪一段铜排出现局部热失效，也无法视觉复核保护动作后的真实降温效果**。P6-V2 新增了以下核心机制：

1. **一阶 Foster 电-热耦合仿真引擎 (`microgrid_electrothermal_sim_node.py`)**：
   - 10 Hz 实时求解各关键设备节点的一阶 Foster 热网络微分方程，并结合 AIDC 脉冲负荷与谐波附加损耗动态更新温度场，通过 `/microgrid/thermal_state` 实时驱动 `thermal_camera_sim` 渲染动态红外热图（无热态流时自动回退静态 YAML，零回归兼容 P5）。
   - 订阅 `/valve_hall/protection_cmd`：收到视觉识别触发的 `ACTIVATE_APF_DAMPING`、`LIMIT_PCS_DISCHARGE_30PCT`、`REROUTE_FEEDER_LOAD`、`SHED_AIDC_NONCRITICAL_LOAD` 后，真实削减谐波与支路损耗，驱动 THD 快速压降至 `<= 3.1%` 并令对应故障热点沿 Foster 曲线真实降温。
2. **电气遥测驱动的动态巡检优先级重排 (`enable_telemetry_priority: true`)**：
   - `corridor_mission_runner` 实时订阅 `/microgrid/telemetry` 的 `zone_risk_scores`，对比各区域综合电气风险分；当并网枢纽 `pcc_burn_hot` 风险高于 `bess_pcs_hot` 时，起飞后立即动态重排航线队列并发布 `PRIORITY_REORDERED:PCC_FIRST`，优先前往 `WP3_PCC_GRID_NODE` 投入 APF 阻尼滤波器，再折返巡检 `WP2_BESS_PCS_STORAGE`。
3. **深度图前景遮挡感知 NBV 避让 (`occlusion_nbv_offset_m: 1.50`)**：
   - 巡检 AIDC 配电铜排前侧存在钢结构立柱遮挡时，`corridor_mission_runner` 结合 `/camera/depth/image_raw` 识别前景立柱遮挡，自动将双视角 NBV 侧移偏移从 `1.25 m` 扩大至 `1.50 m`（标注 `[遮挡避让]`），从立柱左右两侧获取无遮挡近距热图与 RGB 特写。
4. **保护动作后 2.2 s 闭环降温复核 (`/mission/cooling_verified`)**：
   - 完成双视角 NBV 复检后，无人机进入 `VERIFYING_COOLING` 阶段额外悬停 `2.2 s`，比对保护联动前后红外目标温度变化 `ΔT`，确认 `ΔT >= 8.0°C` 后发布闭环降温确认事件。
5. **高保真四区 3D 园区与四宫格实时示波器 MP4**：
   - 园区资产 (`microgrid_aidc_park.sdf`) 升级包含：沥青巡检道路与白色边线、`H` 标停机坪、旋转风电机组 (`wind_turbine_source`)、双排铝框光伏阵列与逆变器 (`pv_array_source`)、带散热百叶与顶置空调的储能集装箱 (`bess_storage_unit`)、带散热片与 3 根瓷瓶套管的 PCC 油浸式变压器 (`pcc_substation`)、6.2 m 架空配网线与绝缘子串 (`distribution_feeder`)，以及双层玻璃幕墙+4 座楼顶冷却塔+前侧遮挡立柱的 AIDC 智算大楼 (`aidc_datacenter`)。
   - `demo_video_recorder` 在 `scene_profile == "microgrid_aidc"` 下新增 `620×54` 双通道实时示波器（青色 `THD %` + 橙色 `T_max °C`）、AIDC 实时负荷显示与 `COOLING OK` 闭环计数。
   - 同步修复了 `clearance_safety_guard_node.py` 低空起降误将地面深度判为高压障碍导致吞掉垂直爬升速度的问题（新增 `min_active_altitude_m: 1.25` 并在空中 `RETREAT` 时透传 `linear.z`）。

---

## 三、 园区五类故障、双光融合与调控闭环映射

| 园区区域 | 模拟故障类型 | 致热/故障机理 | 双光融合、NBV 与电-热闭环动作 |
| :--- | :--- | :--- | :--- |
| **网枢纽 (`PCC`)** | `pcc_terminal_burn` (`90.24°C -> 54.17°C`) | 并网节点谐波接触电阻烧蚀（焦灼特征+热点） | **遥测动态提权优先巡检** $\rightarrow$ `rgbt_fusion` 交叉确认 + NBV + `ACTIVATE_APF_DAMPING`（THD 压降至 `3.01%`，`ΔT=36.07°C`） |
| **储区 (`BESS`)** | `bess_pcs_overheat` (`93.80°C -> 55.63°C`) | 储能 PCS 高频振荡隐性过热（外观完好且绿灯常亮） | `thermal_only` 抓出纯可见光盲区 $\rightarrow$ NBV 双视角复检 + `LIMIT_PCS_DISCHARGE_30PCT`（`ΔT=38.17°C`） |
| **网传输 (`Feeder 6.2m`)** | `feeder_joint_overheat` (`87.50°C -> 52.94°C`) | 高空架空配网耐张接头集肤效应过热（人工难以触及） | 高空爬升与跨线规划（`z=7.6m` 越过 `6.2m` 导线）+ `REROUTE_FEEDER_LOAD`（`ΔT=34.56°C`） |
| **荷区铜排 (`AIDC Busbar`)** | `aidc_busbar_overheat` (`91.60°C -> 54.22°C`) | AI 数据中心配电铜排 3 次谐波发热（前侧存在钢柱局部遮挡） | `thermal_only` 识别 + **深度遮挡感知 NBV**（侧移 `1.50 m` 绕柱补拍）+ `SHED_AIDC_NONCRITICAL_LOAD`（`ΔT=37.38°C`） |
| **荷区机柜 (`AIDC Rack`)** | `aidc_fault_led` (`42.0°C`) | 配电柜高亮故障红灯但温度正常（纯红外盲区） | `rgb_only` 补齐盲区 + `INSPECT_AIDC_BREAKER` |

---

## 四、 关键源码与配置索引

- **3D 园区仿真世界**：[`src/inspection_description/worlds/microgrid_aidc_park.sdf`](../src/inspection_description/worlds/microgrid_aidc_park.sdf)
- **一阶 Foster 电-热耦合仿真节点**：[`src/inspection_perception/inspection_perception/microgrid_electrothermal_sim_node.py`](../src/inspection_perception/inspection_perception/microgrid_electrothermal_sim_node.py)
- **动态红外渲染节点**：[`src/inspection_perception/inspection_perception/thermal_camera_sim_node.py`](../src/inspection_perception/inspection_perception/thermal_camera_sim_node.py)
- **动态调度、遮挡 NBV 与降温复核节点**：[`src/inspection_control/inspection_control/corridor_mission_runner_node.py`](../src/inspection_control/inspection_control/corridor_mission_runner_node.py)
- **高压净空门控节点**：[`src/inspection_perception/inspection_perception/clearance_safety_guard_node.py`](../src/inspection_perception/inspection_perception/clearance_safety_guard_node.py)
- **四宫格示波器自动录制节点**：[`src/inspection_perception/inspection_perception/demo_video_recorder_node.py`](../src/inspection_perception/inspection_perception/demo_video_recorder_node.py)
- **P6 任务参数与启动文件**：[`config/microgrid_aidc_mission.yaml`](../src/inspection_bringup/config/microgrid_aidc_mission.yaml) / [`launch/p6_microgrid_aidc.launch.py`](../src/inspection_bringup/launch/p6_microgrid_aidc.launch.py)
- **台账语义映射 (`zone_semantic_rules_json`)**：`rgbt_fusion_detector` 首先基于 RGB/红外特征完成算法融合判定与 3D 反投影，随后按缺陷落入的 3D 设备区台账边界自动映射为标准化电力部件故障名。

---

## 五、 本机最新实测验收结果 (`check_p6.py` 7/7 `[PASS]`)

- **全流程巡检与报告**：9 段四区立体+高空跨线航线 + 自动返航降落（RTL）顺利完成，导出报告目录 `reports/run_20261214_093656_microgrid_aidc_demo`；
- **动态优先重排与决策联动**：触发 `PRIORITY_REORDERED:PCC_FIRST`（先巡检 `WP3_PCC_GRID_NODE` 再折返 `WP2_BESS_PCS_STORAGE`），全程触发 **4 次对称双视角 NBV 动态插点**（含 AIDC 铜排 `[遮挡避让]`）与 **5 次电力调控联动**（`['ACTIVATE_APF_DAMPING', 'LIMIT_PCS_DISCHARGE_30PCT', 'REROUTE_FEEDER_LOAD', 'SHED_AIDC_NONCRITICAL_LOAD', 'INSPECT_AIDC_BREAKER']`）；
- **电-热-视觉双向闭环指标**：
  - 电网总谐波畸变率：`THD 峰值 = 8.96%` $\rightarrow$ APF 投入治理后 **`3.01%`**；
  - 4 处热点闭环降温复核全部通过（`4/4`，最小降温幅度 **`ΔT = 34.56°C`**）：
    - `pcc_terminal_burn`: `90.24°C -> 54.17°C`（`ΔT=36.07°C`）
    - `bess_pcs_overheat`: `93.80°C -> 55.63°C`（`ΔT=38.17°C`）
    - `feeder_joint_overheat`: `87.50°C -> 52.94°C`（`ΔT=34.56°C`）
    - `aidc_busbar_overheat`: `91.60°C -> 54.22°C`（`ΔT=37.38°C`）
- **3D 定位与聚类去重精度**：5 处故障零漏检、零重复，命中帧 `[36, 26, 23, 22, 18]`，3D 世界坐标误差全部 `< 0.75 m`：
  - `bess_pcs_overheat`: **`0.02 m`**
  - `pcc_terminal_burn`: **`0.08 m`**
  - `feeder_joint_overheat`: **`0.15 m`**
  - `aidc_busbar_overheat`: **`0.18 m`**
  - `aidc_fault_led`: **`0.05 m`**
- **双光特写与高清演示视频**：5 张 `1280×480` 左 RGB + 右红外并排特写图全部有效；自动录制 [`demos/microgrid_aidc_demo.mp4`](../demos/microgrid_aidc_demo.mp4)（`1280×720` H.264，645 帧，`1.57 MB`）。

![P6-V2 风光储网荷与 AIDC 电热视觉双向闭环四宫格预览](./assets/p6_microgrid_aidc_preview.png)

---

## 六、 快速运行与自动化验收

```bash
# 1. 在 Windows 同步编译更新到 WSL2 ~/powerline_uav_ws
powershell -ExecutionPolicy Bypass -File "c:\Users\Gxy\Desktop\Embodied AI\powerline_uav_inspection\scripts\sync_build.ps1"

# 2. WSL2 终端 A：启动 P6-V2 园区双光巡检 + RViz2 + 自动录制四宫格示波器 MP4
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash
ros2 launch inspection_bringup p6_microgrid_aidc.launch.py auto_start:=true

# 3. 自动化 7 项闭环验收（先以 headless:=true auto_start:=false 启动终端 A，再于终端 B 运行）
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p6.py"
```
