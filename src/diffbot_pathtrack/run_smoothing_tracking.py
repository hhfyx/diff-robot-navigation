#!/usr/bin/env python3
"""任务 7 一键复现：路径平滑（贝塞尔 / B 样条）+ 纯跟踪评估。

与 planner_bench/run_benchmark.py 对应，直接以源码方式运行：

    python3 src/diffbot_pathtrack/run_smoothing_tracking.py

安装后也可用：
    ros2 run diffbot_pathtrack smoothing_tracking_bench
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from diffbot_pathtrack.cli import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
