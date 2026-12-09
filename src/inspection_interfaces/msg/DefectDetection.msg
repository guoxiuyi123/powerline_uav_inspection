# 统一输电缺陷检测结果（解耦 OpenCV 与 yolo_ros 电力权重）
std_msgs/Header header

# 检测器来源（例如 "opencv" 或 "yolo_ros"）
string detector_source

# 缺陷类别（例如 "bird_nest" / "foreign_object" / "insulator_defect"）
string defect_type

# 置信度 (0.0 ~ 1.0)
float32 confidence

# 是否包含有效 3D 坐标
bool has_3d

# 缺陷在 odom 世界坐标系下的 3D 位置（单位：米）
geometry_msgs/Point position_in_odom

# 相机到缺陷的直线距离（单位：米）
float32 distance_m

# 归一化目标框中心偏移 [-1, 1]，供 2 轴云台视觉伺服 (IBVS) 使用
float32 bbox_cx_norm
float32 bbox_cy_norm
