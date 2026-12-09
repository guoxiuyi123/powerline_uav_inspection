# 第 4 阶段 (P4)：`yolo_ros` 热插拔、真实航拍回放与端到端延迟基准评测

> **阶段目标**：彻底打通**仿真算法原型 -> 工业级深度学习热插拔 -> 真实航拍数据评测 -> 量化性能报告**全闭环。无需修改一行控制、伺服与建图代码，即可通过 `yolo_defect_adapter` 热插拔切换为 `yolo_ros` 电力权重推理，并利用 `latency_profiler` 自动采集端到端 FPS 与毫秒级 P50/P95 延迟基准。

---

## Step 1：理解算法热插拔与性能探针架构

### 1.1 接口解耦契约 (`DefectArray`) 与零依赖隔离

```text
  [检测算法层 (可热插拔)]                       [业务层 (零修改复用)]
   ├─ powerline_defect_detector (OpenCV)  ──┐
   │                                        ├──> /inspection/defects (DefectArray) ──┬─> gimbal_visual_servo (IBVS)
   └─ yolo_ros ──> yolo_defect_adapter   ───┘                                       └─> defect_mapper (3D去重+报告)
                     └─ 运行时懒加载 yolo_msgs，不绑死 ~/powerline_uav_ws 编译
```

- **核心工程设计**：`yolo_defect_adapter` 在 `main()` 启动瞬间才动态 `import yolo_msgs.msg.DetectionArray`。这保证 `~/powerline_uav_ws` 可以完全独立于 `~/ros2_ws` 单独编译，只有真正需要启用 `yolo_ros` 时才加载外部工作空间。
- **YAML 类别映射 + 未命中透传**（`config/yolo_class_mapping.yaml`）：
  - 若第三方电力数据集标签为 `nest`、`kite`、`broken_insulator` 等名称，适配器按大小写无关映射自动归一化为 `bird_nest` / `foreign_object` / `insulator_defect`；
  - 若使用通用权重（例如本机 COCO `yolov8m.pt`），未命中映射表的标签默认通过 `passthrough_unmapped:=true` 透传原名，立刻就能验证端到端推理链路与 IBVS 跟踪。

---

## Step 2：体验三种 P4 典型工作流

### 场景 A：离线合成输电航拍流（零外部素材开箱评测）

```bash
# WSL 终端 A：启动合成航拍流 (15 Hz) + OpenCV 检测器 + 延迟探针
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash
ros2 launch inspection_bringup p4_eval_and_yolo.launch.py mode:=offline detector:=opencv source_type:=synthetic use_rviz:=false
```

```bash
# WSL 终端 B：实时查看每秒汇总 JSON 或导出基准报告
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash
ros2 topic echo /metrics/summary --once
ros2 service call /metrics/export_benchmark std_srvs/srv/Trigger "{}"
```

### 场景 B：接入本地真实输电航拍视频 / CPLID 图片数据集

```bash
# 回放本地 .mp4 航拍巡检视频
ros2 launch inspection_bringup p4_eval_and_yolo.launch.py \
  mode:=offline detector:=yolo source_type:=video \
  source_path:="/mnt/c/path/to/powerline_patrol.mp4" use_rviz:=false

# 或逐帧回放开源数据集图片目录（支持 .jpg/.png）
ros2 launch inspection_bringup p4_eval_and_yolo.launch.py \
  mode:=offline detector:=yolo source_type:=images \
  source_path:="/mnt/c/path/to/CPLID_images" publish_hz:=10.0 use_rviz:=false
```

### 场景 C：一键热插拔启动 `yolo_ros`（支持自定义微调 `.pt` 权重）

```bash
# 终端 A：启动 Gazebo 仿真或离线媒体流，并把检测器切到 yolo 适配器
source /opt/ros/jazzy/setup.bash
source ~/powerline_uav_ws/install/setup.bash
ros2 launch inspection_bringup p4_eval_and_yolo.launch.py mode:=gazebo detector:=yolo

# 终端 B：一键加载 ~/ros2_ws 并用正确参数拉起 yolo_ros（默认用 ~/ros2_ws/yolov8m.pt）
bash "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/run_powerline_yolo.sh"

# 如已微调好自己的电力 YOLO 权重，只需将路径作为第 1 参数传入：
# （若是在纯 RGB 离线视频下无深度图，第 2 参数传 False 关闭 3D）
bash "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/run_powerline_yolo.sh" ~/weights/powerline_best.pt False
```

> **重要兼容参数细节**：`run_powerline_yolo.sh` 已内置 Gazebo 深度单位兼容性关键配置：
> `depth_image_units_divisor:=1`（Gazebo 深度图编码为 `32FC1` 单位米；若接实体深度相机 `16UC1` 毫米格式才需改回 `1000`），且 QoS 与相机话题严格按 `BEST_EFFORT` (`reliability:=2`) 对齐。

---

## Step 3：端到端延迟探针原理与实测数据解读

`latency_profiler` 节点基于同一个 **ROS 时钟（物理机壁钟或 Gazebo `/clock` 仿真时钟）** 衡量从图像诞生 (`camera/rgb/image_raw` 携带原始时间戳并在 `DefectArray.header.stamp` 严格透传) 到感知模块出帧之间的全链路毫秒级耗时：

$$\text{latency\_ms} = \frac{\text{Clock.now()} - \text{DefectArray.header.stamp}}{10^6}$$

### 实测验收结果（本机 WSL2 + ROS 2 Jazzy + D3D12 实测）

| 测试模式 | 相机输入帧率 | 检测输出帧率 | 平均延迟 (Mean) | 中位延迟 (P50) | 95 分位延迟 (P95) | 峰值延迟 (Max) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **离线合成输电流 (`offline + opencv`)** | `8.25 Hz` | `3.64 Hz` | `5.67 ms` | `5.18 ms` | `7.79 ms` | `10.22 ms` |
| **Gazebo 走廊仿真 (`gazebo + opencv`)** | `4.79 Hz` | `4.58 Hz` | `109.25 ms` | `108.0 ms` | `108.0 ms` | `196.0 ms` |

- **数据差异解读（面试高分答题点）**：
  - 离线纯 OpenCV 分割+绘图链路端到端仅耗时 **`5.18 ms`**（中位），说明感知节点自身几乎没有算法计算瓶颈；
  - 在 Gazebo 全场景物理+渲染+跨进程桥接链路中，从相机曝光时间戳到检测+5x5深度反投影+6级动态TF2变换完成输出，全链路中位延迟 **`108.0 ms`**，足以稳定支撑 5~10 Hz 的低速巡检云台 IBVS 闭环和 `Track-to-Map` 空间去重建图。

---

## Step 4：运行 P4 全阶段自动化验收脚本

```bash
# 1. 验证离线媒体回放与基准报告导出
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p4.py" --phase offline

# 2. 验证 yolo_defect_adapter 对真实 yolo_msgs 的 YAML 映射、透传与 3D 转发
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p4.py" --phase yolo_adapter

# 3. 验证 Gazebo 全系统下的端到端延迟探针统计与导出
python3 "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/check_p4.py" --phase gazebo
```
