# 电力电子双排换流阀厅双光(RGB-T)与动态NBV立体巡检诊断报告 (run_20261209_153820_valve_hall_rgbt_demo)

- **生成时间**：2026-12-09 15:38:20
- **已确认缺陷总数**：`4` 处（空间聚类去重后）

## 一、缺陷汇总清单

| 编号 | 缺陷类型 | 中文说明 | 世界坐标 `odom (x, y, z)` (m) | 最近观测距 (m) | 确认帧数 | 最高置信度 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| #1 | `igbt_overheat` | IGBT功率模块隐性过热 (仅红外可见) | `(0.52, -2.98, 5.19)` | 2.96 | 65 | 0.93 |
| #2 | `busbar_thermal_burn` | 直流母排端子烧蚀过热 (RGB-T双光确认) | `(6.59, -2.93, 3.60)` | 2.96 | 47 | 0.97 |
| #3 | `submodule_fault_led` | 换流阀子模块旁路告警灯 (仅RGB可见) | `(12.49, 2.92, 3.37)` | 3.34 | 19 | 0.92 |
| #4 | `igbt_overheat` | IGBT功率模块隐性过热 (仅红外可见) | `(4.49, 2.95, 2.21)` | 2.88 | 60 | 0.93 |

## 二、缺陷最佳居中特写抓拍

### 缺陷 #1：IGBT功率模块隐性过热 (仅红外可见) (`igbt_overheat`)
- **3D 世界坐标 (`odom`)**：`(0.52, -2.98, 5.19)` m
- **检测来源**：`thermal_only` | **命中帧数**：65 | **最高置信度**：0.93

![igbt_overheat](./defect_1_igbt_overheat.png)

### 缺陷 #2：直流母排端子烧蚀过热 (RGB-T双光确认) (`busbar_thermal_burn`)
- **3D 世界坐标 (`odom`)**：`(6.59, -2.93, 3.60)` m
- **检测来源**：`rgbt_fusion` | **命中帧数**：47 | **最高置信度**：0.97

![busbar_thermal_burn](./defect_2_busbar_thermal_burn.png)

### 缺陷 #3：换流阀子模块旁路告警灯 (仅RGB可见) (`submodule_fault_led`)
- **3D 世界坐标 (`odom`)**：`(12.49, 2.92, 3.37)` m
- **检测来源**：`rgb_only` | **命中帧数**：19 | **最高置信度**：0.92

![submodule_fault_led](./defect_3_submodule_fault_led.png)

### 缺陷 #4：IGBT功率模块隐性过热 (仅红外可见) (`igbt_overheat`)
- **3D 世界坐标 (`odom`)**：`(4.49, 2.95, 2.21)` m
- **检测来源**：`thermal_only` | **命中帧数**：60 | **最高置信度**：0.93

![igbt_overheat](./defect_4_igbt_overheat.png)

