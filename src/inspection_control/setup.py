from setuptools import find_packages, setup

package_name = "inspection_control"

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
    description="输电线路巡检无人机 3D 航点飞行控制与云台角度控制功能包。",
    license="Apache-2.0",
    extras_require={
        "test": ["pytest"],
    },
    entry_points={
        "console_scripts": [
            "uav_waypoint_server = inspection_control.uav_waypoint_server:main",
            "gimbal_controller = inspection_control.gimbal_controller_node:main",
            "gimbal_visual_servo = inspection_control.gimbal_visual_servo_node:main",
            "corridor_mission_runner = inspection_control.corridor_mission_runner_node:main",
        ],
    },
)
