# 第 6 阶段 (P6)：新能源 + 储能 + AI 数据中心（源-网-荷-储）谐波致热双光巡检

> **场景定位**：本阶段将 P1~P5 构建的 RGB-T 双光感知、云台视觉伺服、动态 NBV 重规划与 3D 空间聚类底座迁移至 **「风电+光伏（源）+ 电化学储能（储）+ AI 数据中心（荷）+ 配网并网枢纽（网）」一体化高保真园区**。系统严格恪守**无人机巡检边界**：以微网谐波/振荡与一阶 Foster 热网络作为致热背景仿真，专注**多模态缺陷检出、复杂遮挡绕飞 NBV 补拍、高精 3D 定位建图与分级告警上报（预留后台运维/调度接口）**，不越界直接反向控制电网设备。

---

## 一、 场景电气背景：为什么“源-网-荷-储”易发谐波致热？

在高比例新能源与大功率智算中心并存的园区微网中，存在三类叠加诱因：

1. **高渗透电力电子开关谐波（源 + 储）**：风电变流器、光伏逆变器与储能双向变流器（PCS）高频开关工作会在交流侧注入高次特征谐波与宽频分量；
2. **脉冲式算力负载冲击（荷 - AIDC）**：AI 数据中心集群随训练/推理同步产生脉冲级功率阶跃变化（`4.2 MW -> 12.09 MW`），激发变流器控制环与线路阻抗耦合振荡（`185 Hz`），导致电网总谐波畸变率（THD）从 `2.65%` 飙升至 `~8.96%`，同时开关电源产生大量 3 次谐波在中线/配电铜排中叠加；
3. **三类核心物理致热机制**：
   - **集肤效应**：高频谐波电流向导线及配电铜排表层集中，有效截面减小、等效交流电阻飙升，导致总电流未超额定值却发生剧烈发热；
   - **接触电阻热恶化**：并网节点（PCC）油浸式变压器端子及高空架空线路耐张接头存在接触电阻，振荡电流反复冲击引起热胀氧化与早期烧蚀；
   - **储能高频平抑发热**：储能 PCS 频繁吞吐功率平抑电压波动，内部功率模块易出现局部热失控隐患。

---

## 二、 核心架构与巡检职责边界

电气侧后台监测虽可发现母线总谐波畸变率（THD）飙升或振荡告警，但**无法定位园区内具体哪一颗接头、哪一段铜排出现局部热失效**。本阶段按严格职责边界构建以下模块：

1. **源-网-荷-储谐波致热背景仿真引擎 (`microgrid_electrothermal_sim_node.py`)**：
   - 10 Hz 实时模拟新能源波动、AIDC 脉冲负荷阶跃与电网谐波 THD 演化，结合一阶 Foster 热网络微分方程驱动 `/microgrid/thermal_state`，令 `thermal_camera_sim` 动态渲染故障设备高热特征（无热态流时回退静态 YAML，零回归兼容 P5），并通过 `/microgrid/telemetry` 向地面监控仪表盘实时发布谐波、负载与温度背景。
2. **空间顺序立体+高空跨线巡检与深度遮挡感知 NBV (`corridor_mission_runner_node.py`)**：
   - 无人机按园区空间拓扑顺序（`BESS 储能 -> PCC 并网枢纽 -> 6.2m 架空配网线 -> 越线跨飞 -> AIDC 配电铜排 -> AIDC 配电柜 -> RTL 归巢`）顺畅巡检。
   - 巡检 AIDC 配电铜排时，前方存在钢结构立柱遮挡，`corridor_mission_runner` 结合 `/camera/depth/image_raw` 识别前景立柱遮挡，自动将双视角 NBV 侧移偏移从 `1.25 m` 扩大至 `1.50 m`（日志标注 `[遮挡避让]`），从立柱左右两侧完成无遮挡补拍取证。
3. **分级告警上报与后台运维接口预留 (`interface_mode: inspection_alert_uplink`)**：
   - 无人机完成 3D 定位与复检取证后，面向后台调度/运维系统发布标准化分级告警 JSON（包含时间戳、故障台账名、分级告警码、精确 3D 世界坐标与现场描述），预留给电网侧调度或人工运维工单系统消费。
4. **高保真四区 3D 园区与四宫格宽幅 2D 巡检大屏 MP4**：
   - 园区资产 (`microgrid_aidc_park.sdf`) 包含：沥青巡检道路与白色边线、`H` 标停机坪、旋转风电机组 (`wind_turbine_source`)、双排铝框光伏阵列与逆变器 (`pv_array_source`)、带散热百叶与顶置空调的储能集装箱 (`bess_storage_unit`)、带散热片与 3 根瓷瓶套管的 PCC 油浸式变压器 (`pcc_substation`)、6.2 m 架空配网线与绝缘子串 (`distribution_feeder`)，以及双层玻璃幕墙+4 座楼顶冷却塔+前侧遮挡立柱的 AIDC 智算大楼 (`aidc_datacenter`)。
   - `demo_video_recorder` 在 `scene_profile == "microgrid_aidc"` 下左上标题显示 `3D MICROGRID OVERVIEW`，右下采用宽幅 **2D 园区航迹图 + 黄色 NBV 绕障插点 + 实时 `PHASE` / `NBV REPLANS | CONFIRMED FAULTS | ALERTS` + `FAULT ALERT (UPLINK)` 分级告警栏**。
   - 同时保留了 `clearance_safety_guard_node.py` 低空地面深度误检豁免（`min_active_altitude_m: 1.25` 并在空中 `RETREAT` 时透传 `linear.z`）修复。

---

## 三、 园区五类故障、双光融合与分级告警映射

| 巡检顺序与区域 | 模拟故障类型 | 致热/故障机理 | 双光融合、NBV 绕障与分级告警上报 |
| :--- | :--- | :--- | :--- |
| **1. 储区 (`BESS`)** | `bess_pcs_overheat` (`94.8°C`) | 储能 PCS 高频振荡隐性过热（外观完好且绿灯常亮） | `thermal_only` 抓出纯可见光盲区 $\rightarrow$ NBV 双视角复检 + `ALERT_L1_BESS_PCS_HOTSPOT` |
| **2. 网枢纽 (`PCC`)** | `pcc_terminal_burn` (`90.2°C`) | 并网开关节点谐波接触电阻烧蚀（焦灼特征+热点） | `rgbt_fusion` 跨谱交叉确认 $\rightarrow$ NBV 双视角复检 + `ALERT_L1_PCC_THERMAL_BURN` |
| **3. 网传输 (`Feeder 6.2m`)** | `feeder_joint_overheat` (`87.5°C`) | 高空架空配网耐张接头集肤效应过热（人工难以触及） | 高空爬升与跨线规划（`z=7.6m` 越过 `6.2m` 导线）+ `ALERT_L2_FEEDER_JOINT_HOT` |
| **4. 荷区铜排 (`AIDC Busbar`)** | `aidc_busbar_overheat` (`91.6°C`) | AI 数据中心配电铜排 3 次谐波发热（前侧存在钢柱局部遮挡） | `thermal_only` 识别 + **深度遮挡感知 NBV**（侧移 `1.50 m` 绕柱补拍）+ `ALERT_L1_AIDC_BUSBAR_HOT` |
| **5. 荷区机柜 (`AIDC Rack`)** | `aidc_fault_led` (`42.0°C`) | 配电柜高亮故障红灯但温度正常（纯红外盲区） | `rgb_only` 补齐盲区 + `ALERT_L2_AIDC_CABINET_LED` |

---

## 四、 关键源码与配置索引

- **3D 园区仿真世界**：[`src/inspection_description/worlds/microgrid_aidc_park.sdf`](../src/inspection_description/worlds/microgrid_aidc_park.sdf)
- **谐波致热背景仿真节点**：[`src/inspection_perception/inspection_perception/microgrid_electrothermal_sim_node.py`](../src/inspection_perception/inspection_perception/microgrid_electrothermal_sim_node.py)
- **动态红外渲染节点**：[`src/inspection_perception/inspection_perception/thermal_camera_sim_node.py`](../src/inspection_perception/inspection_perception/thermal_camera_sim_node.py)
- **巡检调度、遮挡感知 NBV 与告警上报节点**：[`src/inspection_control/inspection_control/corridor_mission_runner_node.py`](../src/inspection_control/inspection_control/corridor_mission_runner_node.py)
- **高压净空门控节点**：[`src/inspection_perception/inspection_perception/clearance_safety_guard_node.py`](../src/inspection_perception/inspection_perception/clearance_safety_guard_node.py)
- **四宫格宽幅 2D 巡检仪表盘录制节点**：[`src/inspection_perception/inspection_perception/demo_video_recorder_node.py`](../src/inspection_perception/inspection_perception/demo_video_recorder_node.py)
- **P6 任务参数与启动文件**：[`config/microgrid_aidc_mission.yaml`](../src/inspection_bringup/config/microgrid_aidc_mission.yaml) / [`launch/p6_microgrid_aidc.launch.py`](../src/inspection_bringup/launch/p6_microgrid_aidc.launch.py)
- **台账语义映射 (`zone_semantic_rules_json`)**：`rgbt_fusion_detector` 首先基于 RGB/红外特征完成算法融合判定与 3D 反投影，随后按缺陷落入的 3D 设备区台账边界自动映射为标准化电力部件故障名。

---

## 五、 本机最新实测验收结果 (`check_p6.py` 7/7 `[PASS]`)

- **全流程顺序巡检与报告**：9 段四区顺序立体+高空跨线航线（`WP1 -> WP2(BESS) -> WP3(PCC) -> WP4(FEEDER) -> WP5(CROSS) -> WP6(AIDC BUS) -> WP7(AIDC RACK) -> WP8/WP9(RTL)`）顺利完成，导出报告目录 `reports/run_20261214_162009_microgrid_aidc_demo`；
- **遮挡感知 NBV 与分级告警上报**：全程触发 **4 次对称双视角 NBV 动态插点**（含 AIDC 铜排 1 次 `[遮挡避让]` 绕柱补拍）与 **5 次标准化分级告警上报**（`['ALERT_L1_BESS_PCS_HOTSPOT', 'ALERT_L1_PCC_THERMAL_BURN', 'ALERT_L2_FEEDER_JOINT_HOT', 'ALERT_L1_AIDC_BUSBAR_HOT', 'ALERT_L2_AIDC_CABINET_LED']`）；
- **背景致热监测与纯巡检边界**：AIDC 负荷脉冲阶跃峰值 **`12.09 MW`**、电网谐波 **`THD 峰值 = 8.96%`**，巡检侧零越界控制/降温行为；
- **3D 定位与聚类去重精度**：5 处故障零漏检、零重复，命中帧 `[66, 61, 57, 77, 29]`，3D 世界坐标误差全部 `< 0.75 m`：
  - `bess_pcs_overheat`: **`0.07 m`**
  - `pcc_terminal_burn`: **`0.08 m`**
  - `feeder_joint_overheat`: **`0.09 m`**
  - `aidc_busbar_overheat`: **`0.10 m`**
  - `aidc_fault_led`: **`0.07 m`**
- **双光特写与高清演示视频**：5 张 `1280×480` 左 RGB + 右红外并排特写图全部有效；自动录制 [`demos/microgrid_aidc_demo.mp4`](../demos/microgrid_aidc_demo.mp4)（`1280×720` H.264，519 帧，`1.71 MB`）。

![P6 风光储网荷与 AIDC 谐波致热双光巡检四宫格预览](./assets/p6_microgrid_aidc_preview.png)

---

## 六、 快速运行与自动化验收

```bash
# 1. 在 Windows 同步编译更新到 WSL2 ~/powerline_uav_ws
powershell -ExecutionPolicy Bypass -File "c:\Users\Gxy\Desktop\Embodied AI\powerline_uav_inspection\scripts\sync_build.ps1"

# 2. WSL2 终端 A：启动 P6 园区双光巡检 + RViz2 + 自动录制四宫格 MP4
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash
ros2 launch inspection_bringup p6_microgrid_aidc.launch.py auto_start:=true

# 3. 自动化 7 项验收（先以 headless:=true auto_start:=false 启动终端 A，再于终端 B 运行）
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p6.py"
```
