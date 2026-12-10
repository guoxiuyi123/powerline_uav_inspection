# 第 6 阶段 (P6)：新能源 + 储能 + AI 数据中心（源-网-荷-储）谐波致热双光巡检

> **场景定位**：本阶段将 P1~P5 构建的 RGB-T 双光感知、云台视觉伺服、动态 NBV 重规划与 3D 空间聚类底座迁移至 **「新能源（源）+ 电化学储能（储）+ AI 数据中心（荷）+ 配网并网枢纽（网）」一体化园区**，聚焦**高比例电力电子化微网谐波与宽频振荡引发的隐性局部过热**定位诊断。

---

## 一、 场景电气背景：为什么“源-网-荷-储”易发谐波致热？

在高比例新能源与大功率智算中心并存的园区微网中，存在三类叠加诱因：

1. **高渗透电力电子开关谐波（源 + 储）**：光伏逆变器、储能双向变流器（PCS）高频开关工作会在交流侧注入高次特征谐波与宽频分量；
2. **脉冲式算力负载冲击（荷 - AIDC）**：AI 数据中心集群随训练/推理同步产生毫秒级功率阶跃变化，易激发变流器控制环与线路阻抗耦合振荡，同时开关电源产生大量 3 次谐波在中线/配电铜排中叠加；
3. **三类核心物理致热机制**：
   - **集肤效应**：高频谐波电流向导线及配电铜排表层集中，有效截面减小、等效交流电阻飙升，导致总电流未超额定值却发生剧烈发热；
   - **接触电阻热恶化**：并网节点（PCC）端子及高空架空线路耐张接头存在接触电阻，振荡电流反复冲击引起热胀氧化与早期烧蚀；
   - **储能高频平抑发热**：储能 PCS 频繁吞吐功率平抑电压波动，内部功率模块易出现局部热失控隐患。

---

## 二、 视觉感知与无人机路径规划的协同分工

电气侧后台监测虽可发现母线总谐波畸变率（THD）或振荡告警，但**无法精准定位园区内具体哪一颗接头、哪一段铜排出现局部热失效**。本系统按以下闭环解决该痛点：

| 园区区域 | 模拟故障类型 | 致热/故障机理 | 双光融合与路径规划动作 |
| :--- | :--- | :--- | :--- |
| **储区 (`BESS`)** | `bess_pcs_overheat` (`93.8°C`) | 储能 PCS 高频振荡隐性过热（外观完好且绿灯常亮） | `thermal_only` 抓出纯可见光盲区 $\rightarrow$ NBV 双角度复检 + `LIMIT_PCS_DISCHARGE_30PCT` |
| **网枢纽 (`PCC`)** | `pcc_terminal_burn` (`89.2°C`) | 并网开关节点谐波接触电阻烧蚀（焦灼特征+热点） | `rgbt_fusion` 跨谱交叉确认 $\rightarrow$ NBV 复检 + `ACTIVATE_APF_DAMPING` |
| **网传输 (`Feeder 6.2m`)** | `feeder_joint_overheat` (`87.5°C`) | 高空架空配网耐张接头过热（人工难以直接触及） | 高空自主爬升与安全跨线规划（`z=7.6m` 越过 `6.2m` 导线）+ `REROUTE_FEEDER_LOAD` |
| **荷区铜排 (`AIDC Busbar`)** | `aidc_busbar_overheat` (`91.6°C`) | AI 数据中心配电铜排 3 次谐波集肤发热（前侧存在钢柱局部遮挡） | `thermal_only` 识别 + 动态 NBV 左右换视角绕开柱体遮挡补拍 + `SHED_AIDC_NONCRITICAL_LOAD` |
| **荷区机柜 (`AIDC Rack`)** | `aidc_fault_led` (`42.0°C`) | 配电柜高亮故障红灯但温度正常（纯红外盲区） | `rgb_only` 补齐盲区 + `INSPECT_AIDC_BREAKER` |

---

## 三、 四区 3D 场景与台账语义映射机制

- **3D 园区场景**：[`converter/worlds/microgrid_aidc_park.sdf`](../src/inspection_description/worlds/microgrid_aidc_park.sdf)
- **核心任务配置**：[`config/microgrid_aidc_mission.yaml`](../src/inspection_bringup/config/microgrid_aidc_mission.yaml)
- **台账语义映射 (`zone_semantic_rules_json`)**：`rgbt_fusion_detector` 首先基于红外/RGB 像素特征完成纯算法融合判定与 3D 坐标反投影，随后根据缺陷落入的 3D 空间设备区台账边界，自动标注出标准化电力台账缺陷名（`bess_pcs_overheat` 等），实现**通用检测器向具体场站资产名称的无侵入适配**。

---

## 四、 本机实测验收结果 (`check_p6.py` 6/6 `[PASS]`)

- **全流程巡检**：9 段四区立体+高空跨线航线 + 自动返航降落归巢（RTL）顺利完成；
- **动态决策次数**：触发 **4 次对称双视角 NBV 动态插点** 与 **5 次电力调控联动**；
- **3D 定位与去重精度**：5 处故障零漏检、零重复，命中帧 `[52, 40, 41, 54, 15]`，世界坐标误差分别为：
  - `bess_pcs_overheat`: **`0.12 m`**
  - `pcc_terminal_burn`: **`0.08 m`**
  - `feeder_joint_overheat`: **`0.09 m`**
  - `aidc_busbar_overheat`: **`0.14 m`**
  - `aidc_fault_led`: **`0.02 m`**
- **生成演示视频与预览**：[`demos/microgrid_aidc_demo.mp4`](../demos/microgrid_aidc_demo.mp4)（`1280×720` H.264，525 帧，`1.32 MB`）。

![P6 源网荷储与 AIDC 四宫格实测预览](./assets/p6_microgrid_aidc_preview.png)

---

## 五、 快速运行与自动化验收

```bash
# 1. 在 Windows 同步编译更新到 WSL2 ~/powerline_uav_ws
powershell -ExecutionPolicy Bypass -File "c:\Users\Gxy\Desktop\Embodied AI\powerline_uav_inspection\scripts\sync_build.ps1"

# 2. WSL2 终端 A：启动 P6 园区双光巡检 + RViz2 + 自动录制四宫格 MP4
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash
ros2 launch inspection_bringup p6_microgrid_aidc.launch.py auto_start:=true

# 3. 自动化验收（先以 headless:=true auto_start:=false 启动终端 A，再于终端 B 运行）
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p6.py"
```
