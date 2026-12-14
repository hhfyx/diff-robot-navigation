from setuptools import setup

package_name = "diffbot_calib"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hhfyx",
    maintainer_email="1792472354@qq.com",
    description="实车标定脚本（直线/旋转/方形/IMU）",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "straight_line = diffbot_calib.straight_line:main",
            "rotate_in_place = diffbot_calib.rotate_in_place:main",
            "square_path = diffbot_calib.square_path:main",
            "imu_static = diffbot_calib.imu_static:main",
        ],
    },
)
