from setuptools import find_packages, setup

package_name = "inspection_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="gxy",
    maintainer_email="gxy@example.com",
    description="输电线路多类缺陷 RGB-D 3D 检测与高压净空安全门控包。",
    license="Apache-2.0",
    extras_require={
        "test": ["pytest"],
    },
    entry_points={
        "console_scripts": [
            "powerline_defect_detector = inspection_perception.defect_detector_node:main",
            "clearance_safety_guard = inspection_perception.clearance_safety_guard_node:main",
            "media_stream_publisher = inspection_perception.media_stream_publisher_node:main",
            "yolo_defect_adapter = inspection_perception.yolo_defect_adapter_node:main",
            "latency_profiler = inspection_perception.latency_profiler_node:main",
            "thermal_camera_sim = inspection_perception.thermal_camera_sim_node:main",
            "rgbt_fusion_detector = inspection_perception.rgbt_fusion_detector_node:main",
            "demo_video_recorder = inspection_perception.demo_video_recorder_node:main",
            "microgrid_electrothermal_sim = inspection_perception.microgrid_electrothermal_sim_node:main",
        ],
    },
)
