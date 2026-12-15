import os
from glob import glob

from setuptools import setup

package_name = "diffbot_pathtrack"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hhfyx",
    maintainer_email="1792472354@qq.com",
    description="Offline path smoothing (Bezier / B-spline) and pure-pursuit tracking benchmark",
    license="BSD-3-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "smoothing_tracking_bench = diffbot_pathtrack.cli:main",
        ],
    },
)
