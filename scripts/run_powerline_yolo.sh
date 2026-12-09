#!/usr/bin/env bash
# 一键热插拔启动 ~/ros2_ws 里的 yolo_ros，接入输电无人机巡检感知管线
# 用法：
#   终端 A 启动仿真或离线流（以 YOLO 适配模式）：
#     ros2 launch inspection_bringup p4_eval_and_yolo.launch.py mode:=gazebo detector:=yolo
#     # 或离线视频：
#     ros2 launch inspection_bringup p4_eval_and_yolo.launch.py mode:=offline detector:=yolo source_type:=video source_path:=/path/to/uav.mp4
#   终端 B 运行本脚本（第 1 参数可替换为自定义电力微调 .pt 权重；第 2 参数控制 use_3d:=True|False）：
#     bash "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/run_powerline_yolo.sh"
#     bash "/mnt/c/Users/Gxy/Desktop/Embodied AI/powerline_uav_inspection/scripts/run_powerline_yolo.sh" ~/weights/powerline_best.pt False

set -euo pipefail

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "${HOME}/ros2_ws/install/setup.bash" ]]; then
    source "${HOME}/ros2_ws/install/setup.bash"
else
    echo "[错误] 未找到 ~/ros2_ws/install/setup.bash，请先编译或确认 yolo_ros 工作空间位置。" >&2
    exit 1
fi
source "${HOME}/powerline_uav_ws/install/setup.bash"
set -u

MODEL_PATH="${1:-/home/gxy/ros2_ws/yolov8m.pt}"
USE_3D="${2:-True}"

if [[ ! -f "${MODEL_PATH}" ]]; then
    echo "[警告] 本地未找到权重文件 ${MODEL_PATH}，将交给 yolo_ros 按默认机制加载。"
fi

echo ">>> 正在以热插拔方式启动 yolo_ros (对接输电无人机相机话题)..."
echo "    model                     := ${MODEL_PATH}"
echo "    use_3d                    := ${USE_3D}"
echo "    input_image_topic         := /camera/rgb/image_raw"
echo "    input_depth_topic         := /camera/depth/image_raw"
echo "    input_depth_info_topic    := /camera/rgb/camera_info"
echo "    depth_image_units_divisor := 1  (Gazebo 深度图为 32FC1 单位米)"
echo "    target_frame              := odom"

exec ros2 launch yolo_bringup yolov8.launch.py \
    model:="${MODEL_PATH}" \
    device:=cuda:0 \
    threshold:=0.30 \
    use_3d:="${USE_3D}" \
    target_frame:=odom \
    input_image_topic:=/camera/rgb/image_raw \
    input_depth_topic:=/camera/depth/image_raw \
    input_depth_info_topic:=/camera/rgb/camera_info \
    image_reliability:=2 \
    depth_image_reliability:=2 \
    depth_info_reliability:=2 \
    depth_image_units_divisor:=1 \
    use_debug:=True
