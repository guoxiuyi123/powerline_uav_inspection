from setuptools import find_packages, setup

package_name = "inspection_mapping"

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
    description="输电线路 3D 缺陷空间聚类去重与图文巡检报告自动生成包。",
    license="Apache-2.0",
    extras_require={
        "test": ["pytest"],
    },
    entry_points={
        "console_scripts": [
            "defect_mapper = inspection_mapping.defect_mapper_node:main",
        ],
    },
)
