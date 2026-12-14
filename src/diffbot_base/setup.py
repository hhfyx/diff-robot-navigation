from setuptools import setup

package_name = "diffbot_base"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", ["config/diffbot_base.yaml"]),
        ("share/" + package_name + "/launch", ["launch/diffbot_base.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hhfyx",
    maintainer_email="1792472354@qq.com",
    description="两轮差速底盘实车串口节点（20 Hz 下发 / 50 Hz 遥测）",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "serial_node = diffbot_base.serial_node:main",
        ],
    },
)
