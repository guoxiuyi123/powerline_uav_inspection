# 输电线路、换流阀厅及源-网-荷-储双光 (RGB-T-D) 无人机自主视觉巡检系统 (`powerline_uav_inspection`)

面向 **ROS 2 Jazzy + Gazebo Harmonic** 的端到端电力与新能源微网巡检无人机仿真开发工程。完整涵盖 **6-DoF 巡飞控制、可控 2 轴云台吊舱、6 级动态 TF2 坐标链、RGB-D/RGB-T 双光多模态 3D 融合定位、云台闭环视觉伺服 (IBVS)、视觉驱动动态 NBV 重规划与保护联动、高压净空安全速度门控、3D 空间聚类去重建图与图文报告生成**，并支持 **`yolo_ros` 权重零改代码热插拔**与**四宫格全链路演示 MP4 自动录制**。

![P6-V2 风光储网荷与 AIDC 电热视觉双向闭环四宫格演示](./docs/assets/p6_microgrid_aidc_preview.png)

> **演示视频**：
> - **P6-V2 风-光-储-网-荷 (AI 数据中心) 电-热-视觉双向闭环**：[`demos/microgrid_aidc_demo.mp4`](./demos/microgrid_aidc_demo.mp4)（`1280×720` H.264，**`1.57 MB`**，包含实时 `THD/T_max` 示波器、遥测优先级动态重排、高空配网跨线、AIDC 遮挡避让 NBV 与保护联动闭环降温）
> - **P5 双排换流阀厅功率模块巡检**：[`demos/valve_hall_rgbt_demo.mp4`](./demos/valve_hall_rgbt_demo.mp4)（`1280×720` H.264，**`1.14 MB`**）

---

## 系统架构图

```text
  [数据源：Gazebo Harmonic 3D 输电走廊 RGB-D  /  media_stream_publisher 航拍视频与图片集]
                                   │
           /camera/rgb/image_raw + /camera/depth/image_raw + /camera/rgb/camera_info
                                   │
          ┌────────────────────────┼────────────────────────┐
          ▼                        ▼                        ▼
  ┌───────────────┐      ┌──────────────────┐     ┌───────────────────┐
  │ 检测器热插拔层 │      │ 高压安全净空监测  │     │ 端到端延迟探针     │
  │ OpenCV / YOLO │      │ (深度图前向ROI采样)│     │ (FPS/P50/P95/导出)│
  └───────┬───────┘      └────────┬─────────┘     └─────────┬─────────┘
          │ /inspection/defects   │ /uav/cmd_vel (Mux门控)   │ /metrics/summary
          ▼                       ▼                         ▼
  ┌───────────────────┐  ┌──────────────────┐     ┌───────────────────┐
  │ 2轴云台视觉伺服    │  │ 3D 航点巡检编排  │     │ 3D缺陷去重与报告   │
  │ (IBVS + 手动仲裁) │  │ (避雷线跨线巡飞)  │     │ (空间聚类+最佳抓拍)│
  └────────┬──────────┘  └────────┬─────────┘     └───────────────────┘
           │                      │
           ▼                      ▼
       [Gazebo Harmonic 6-DoF 无人机 + 2 轴云台 + 2 塔 18m 跨距输电走廊]
```

## 6 级动态云台 TF 坐标链

```text
odom (世界固定系)
 └── uav_base_link              [动态 TF：无人机 6-DoF 飞行位姿]
      └── gimbal_yaw_link       [动态 TF：云台偏航关节]
           └── gimbal_pitch_link [动态 TF：云台俯仰关节]
                └── camera_link [静态 TF：机械系 X前 Y左 Z上]
                     └── camera_optical_frame [静态 TF：光学系 Z前 X右 Y下]
```

---

## 工程阶段与实测量化验收结果 (P1 ~ P6 全部完成)

| 阶段 | 核心交付 | 自动化验收实测结果 | 详细文档 |
| :--- | :--- | :--- | :--- |
| **P1** | 2 塔 18m 跨距输电走廊 + 2 轴云台 6-DoF 无人机 + 动态 TF + Action/Service 控制底座 | **4/4 `[PASS]`**：RGB-D+时钟稳定；6 级 TF 闭环；云台实测到位 `yaw=0.396 / pitch=0.345 rad`；3D 航点到达误差 **`0.237 m`** | [P1 讲义](docs/P1_输电走廊仿真与云台无人机底座.md) |
| **P2** | 3 类电力缺陷 RGB-D 3D 定位 + 云台 IBVS 自动居中 + `Nav -> Safety -> UAV` 安全净空速度门控 | **4/4 `[PASS]`**：`bird_nest` 3D 定位 `(-0.24, 2.59, 7.47)`；IBVS 像素偏心从 `(0.44, 0.24)` 收敛至 `(0.12, 0.04)`；前端净空 **`2.54 m`** 精准触发 `CAUTION` 截断前飞速度 | [P2 讲义](docs/P2_视觉伺服与高压安全避障.md) |
| **P3** | `Track-to-Map` 3D 空间聚类去重（`1.6m` 合并 + `8.5m` 精测窗）+ 全走廊 6 段避线自主巡检 + 图文报告导出 | **4/4 `[PASS]`**：全走廊自主巡飞完成；3 处缺陷零漏检零重复，命中帧 `[39, 50, 34]`，3D 定位误差分别为 **`0.19m` / `0.05m` / `0.18m`**；自动生成图文报告与最佳特写 `.png` | [P3 讲义](docs/P3_3D缺陷去重与自主巡检报告.md) |
| **P4** | `yolo_ros` 电力权重热插拔 + `media_stream_publisher` 真实航拍回放 + `latency_profiler` 端到端基准探针 | **3 阶段全 `[PASS]`**：离线合成流 `3/3` 缺陷实时检出且中位延迟 **`5.18 ms`**；`yolo_defect_adapter` 完成 `yolo_msgs` YAML 映射与透传；Gazebo 仿真 `4.79 Hz` 下端到端中位延迟 **`108.0 ms`**，成功导出 JSON/Markdown 基准报告 | [P4 讲义](docs/P4_YOLO热插拔与延迟基准评测.md) |
| **P5** | 双排大型换流阀厅 **RGB-T-D 双光立体巡检**：三模态互补融合 + 视觉驱动 **NBV 动态抵近重规划** + 保护联动 + RTL 自动返航 + **四宫格 H.264 MP4 自动录制** | **6/6 `[PASS]`**：全闭环 9 段双排立体巡飞+返航降落；触发 **3 次 NBV 动态插点**与 **4 次保护联动**（`DERATE_SUBMODULE_30PCT` 等）；4 处互补故障零漏检零重复，3D 定位误差 **`0.04m / 0.10m / 0.04m / 0.02m`**；导出 `1280×480` 双光报告与 `1.14 MB` 四宫格 MP4 | [P5 启动编排](src/inspection_bringup/launch/p5_valve_hall_rgbt.launch.py) |
| **P6-V2** | **风-光-储-网-荷 (AI 数据中心) 电-热-视觉双向闭环双光巡检**：一阶 Foster 热网络仿真 + 遥测风险动态重排 + 遮挡感知 NBV + 保护联动真实降温复核 + 实时示波器四宫格录制 | **7/7 `[PASS]`**：全闭环 9 段立体+跨线巡检与 RTL；触发 `PRIORITY_REORDERED:PCC_FIRST`、**4 次 NBV 插点**（含 AIDC 遮挡避让）与 **5 次调控联动**；电网 `THD 8.96% -> 3.01%`，4/4 热点降温确认（最小 `ΔT=34.56°C`）；5 处故障零漏检零重复，3D 误差 **`0.02m ~ 0.18m`**；导出双光报告与 `1.57 MB` 四宫格 MP4 | [P6-V2 技术文档](docs/P6_新能源储能与AI数据中心双光巡检.md) |

---

## 核心工程亮点

1. **视觉伺服云台与动态坐标解耦**：构建 `odom -> base_link -> yaw -> pitch -> camera_link -> camera_optical_frame` 6 级实时动态 TF2 链，即使在无人机飞行且云台持续 IBVS 自动居中追踪过程中，仍能将图像缺陷无漂移地反投影至统一 `odom` 世界坐标系。
2. **工业级分层安全控制架构**：采用 Launch 话题重映射将高层导航指令截流至 `/uav/cmd_vel_nav`，由底层高优先级 `clearance_safety_guard` 基于深度图前向 ROI 实时测距并在 `< 3.0 m` 净空门槛主动削减前向速度分量，同时保留横向/爬升/退避自由度；云台接入服务仲裁实现自动 IBVS 与人工接管无缝切换。
3. **算法热插拔与可观测基准体系**：所有下游规划、伺服、建图节点均只依赖标准化 `DefectArray` 契约，通过 `yolo_defect_adapter` 懒加载 `yolo_msgs` 与可配置 YAML 标签映射表，零改代码即可在 OpenCV 与自定义电力 YOLO `.pt` 权重间切换，并由 `latency_profiler` 量化评估 FPS、丢帧率与 P50/P95 延迟。

---

## 目录结构

```text
powerline_uav_inspection/
├── README.md
├── demos/
│   ├── valve_hall_rgbt_demo.mp4               # P5 换流阀厅四宫格 1280x720 演示视频
│   └── microgrid_aidc_demo.mp4                # P6 源网荷储+AIDC 四宫格 1280x720 演示视频
├── docs/
│   ├── assets/                                # P5 / P6 四宫格实测预览图
│   ├── P1_输电走廊仿真与云台无人机底座.md
│   ├── P2_视觉伺服与高压安全避障.md
│   ├── P3_3D缺陷去重与自主巡检报告.md
│   ├── P4_YOLO热插拔与延迟基准评测.md
│   └── P6_新能源储能与AI数据中心双光巡检.md
├── reports/                                   # P3/P5/P6 巡检图文报告与 P4 延迟基准评测报告落盘目录
├── scripts/
│   ├── sync_build.ps1 / sync_build.sh         # Windows -> WSL ~/powerline_uav_ws 一键同步编译
│   ├── run_powerline_yolo.sh                  # 一键热插拔启动 ~/ros2_ws yolo_ros
│   ├── check_p1.py ~ check_p6.py              # P1 ~ P6 端到端自动化验收脚本
└── src/
    ├── inspection_interfaces/                 # [ament_cmake] FlyToWaypoint3D / SetGimbalAngle / GenerateReport / DefectDetection / DefectArray
    ├── inspection_description/                # [ament_python] 2轴云台无人机 Xacro + 输电走廊/双排换流阀厅 SDF + RViz 配置
    ├── inspection_perception/                 # [ament_python] OpenCV/YOLO/RGB-T 双光融合 + 物理热成像仿真 + 净空门控 + 延迟探针 + 视频录制
    ├── inspection_control/                    # [ament_python] 3D 航点飞行 Action + 云台仲裁 + IBVS + 动态 NBV 巡检编排
    ├── inspection_mapping/                    # [ament_python] 3D 缺陷空间聚类去重 + 持久化地图 + 图文报告导出
    └── inspection_bringup/                    # [ament_python] P1~P6 Launch 编排与 YAML / gz_bridge 配置
```

---

## 快速开始

### 1. 一键同步并编译（Windows PowerShell）

```powershell
powershell -ExecutionPolicy Bypass -File "c:\Users\Gxy\Desktop\Embodied AI\powerline_uav_inspection\scripts\sync_build.ps1"
```

### 2. 分阶段一键运行（WSL2 终端 A）

```bash
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash

# P1：巡飞与云台基础底座
ros2 launch inspection_bringup p1_uav_corridor.launch.py

# P2：3 类缺陷 RGB-D 检测 + 2 轴云台视觉伺服 + 高压安全净空避障
ros2 launch inspection_bringup p2_servo_safety.launch.py

# P3：全走廊一键自主巡检 + 3D 缺陷去重 + 图文巡检报告自动导出
ros2 launch inspection_bringup p3_full_patrol.launch.py auto_start:=true

# P4（方式一）：离线合成航拍流 + 延迟基准探针（零外部素材开箱即用）
ros2 launch inspection_bringup p4_eval_and_yolo.launch.py mode:=offline detector:=opencv source_type:=synthetic use_rviz:=false

# P4（方式二）：接入真实航拍视频 + yolo_ros 热插拔（需在另一终端运行 run_powerline_yolo.sh）
ros2 launch inspection_bringup p4_eval_and_yolo.launch.py mode:=offline detector:=yolo source_type:=video source_path:=/path/to/uav.mp4 use_rviz:=false

# P5：双排大型换流阀厅 RGB-T-D 双光立体巡检与动态 NBV 重规划
ros2 launch inspection_bringup p5_valve_hall_rgbt.launch.py auto_start:=true

# P6：新能源 + 储能 + AI 数据中心（源-网-荷-储）谐波致热双光立体巡检
ros2 launch inspection_bringup p6_microgrid_aidc.launch.py auto_start:=true
```

### 3. 导出 P4 延迟基准报告或运行自动化验收（WSL2 终端 B）

```bash
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash

# 手动导出当前运行期延迟与 FPS 基准报告到 reports/benchmark_*
ros2 service call /metrics/export_benchmark std_srvs/srv/Trigger "{}"

# 运行 P3 ~ P6 自动化验收
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p3.py"
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p4.py" --phase offline
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p5.py"
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p6.py"
```
