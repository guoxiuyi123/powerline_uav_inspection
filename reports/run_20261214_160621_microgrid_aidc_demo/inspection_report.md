# 新能源-储能-AI数据中心(源网荷储)谐波致热双光自主巡检诊断报告 (run_20261214_160621_microgrid_aidc_demo)

- **生成时间**：2026-12-14 16:06:21
- **已确认缺陷总数**：`5` 处（空间聚类去重后）

## 一、缺陷汇总清单

| 编号 | 缺陷类型 | 中文说明 | 世界坐标 `odom (x, y, z)` (m) | 最近观测距 (m) | 确认帧数 | 最高置信度 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| #1 | `bess_pcs_overheat` | 储能变流器(PCS)高频振荡隐性过热 (仅红外可见) | `(1.13, -3.00, 2.52)` | 2.94 | 52 | 0.93 |
| #2 | `pcc_terminal_burn` | 并网节点(PCC)谐波接触烧蚀发热 (RGB-T双光确认) | `(7.59, -2.92, 3.21)` | 2.97 | 40 | 0.97 |
| #3 | `feeder_joint_overheat` | 高空配网架空线路耐张接头过热 (仅红外可见) | `(13.45, -2.88, 6.22)` | 2.95 | 37 | 0.93 |
| #4 | `aidc_busbar_overheat` | AI数据中心配电铜排3次谐波集肤发热 (仅红外可见) | `(9.36, 2.88, 2.95)` | 2.36 | 53 | 0.93 |
| #5 | `aidc_fault_led` | AI数据中心配电柜故障告警红灯 (仅RGB可见) | `(2.98, 2.92, 2.42)` | 3.29 | 19 | 0.92 |

## 二、缺陷最佳居中特写抓拍

### 缺陷 #1：储能变流器(PCS)高频振荡隐性过热 (仅红外可见) (`bess_pcs_overheat`)
- **3D 世界坐标 (`odom`)**：`(1.13, -3.00, 2.52)` m
- **检测来源**：`thermal_only` | **命中帧数**：52 | **最高置信度**：0.93

![bess_pcs_overheat](./defect_1_bess_pcs_overheat.png)

### 缺陷 #2：并网节点(PCC)谐波接触烧蚀发热 (RGB-T双光确认) (`pcc_terminal_burn`)
- **3D 世界坐标 (`odom`)**：`(7.59, -2.92, 3.21)` m
- **检测来源**：`rgbt_fusion` | **命中帧数**：40 | **最高置信度**：0.97

![pcc_terminal_burn](./defect_2_pcc_terminal_burn.png)

### 缺陷 #3：高空配网架空线路耐张接头过热 (仅红外可见) (`feeder_joint_overheat`)
- **3D 世界坐标 (`odom`)**：`(13.45, -2.88, 6.22)` m
- **检测来源**：`thermal_only` | **命中帧数**：37 | **最高置信度**：0.93

![feeder_joint_overheat](./defect_3_feeder_joint_overheat.png)

### 缺陷 #4：AI数据中心配电铜排3次谐波集肤发热 (仅红外可见) (`aidc_busbar_overheat`)
- **3D 世界坐标 (`odom`)**：`(9.36, 2.88, 2.94)` m
- **检测来源**：`thermal_only` | **命中帧数**：53 | **最高置信度**：0.93

![aidc_busbar_overheat](./defect_4_aidc_busbar_overheat.png)

### 缺陷 #5：AI数据中心配电柜故障告警红灯 (仅RGB可见) (`aidc_fault_led`)
- **3D 世界坐标 (`odom`)**：`(2.98, 2.92, 2.42)` m
- **检测来源**：`rgb_only` | **命中帧数**：19 | **最高置信度**：0.92

![aidc_fault_led](./defect_5_aidc_fault_led.png)

