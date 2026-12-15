#!/usr/bin/env python3
"""生成两组 AMCL 对照参数（长距离动态场景）。

基线：2026-12-14/params/nav2_dwa_v3.yaml（仓库零改动，只读取副本作为全量 nav2 参数），
该 yaml 的 amcl 段即 2026-12-14 三场景 30 轮的"默认参数"配置。

两组只在 amcl 段的两个维度上不同，其余（导航栈、代价地图、控制器）逐字节相同：
  default      : laser_model_type = likelihood_field, alpha1..5 = 0.2
  beam_tuned   : laser_model_type = beam,             alpha1..5 = 0.02
                 （α 取自 2026-12-14 EKF 实测打滑标定 params/calib_alphas.json，
                   仿真无打滑模型，标定值全部落在裁剪下界 0.02）
"""
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = "/home/hhf/bishe/2026-12-14/params/nav2_dwa_v3.yaml"

VARIANTS = {
    "default": {"laser_model_type": "likelihood_field",
                "alpha1": 0.2, "alpha2": 0.2, "alpha3": 0.2,
                "alpha4": 0.2, "alpha5": 0.2},
    "beam_tuned": {"laser_model_type": "beam",
                   "alpha1": 0.02, "alpha2": 0.02, "alpha3": 0.02,
                   "alpha4": 0.02, "alpha5": 0.02},
}


def main():
    with open(BASE, encoding="utf-8") as f:
        base = yaml.safe_load(f)
    for name, over in VARIANTS.items():
        d = yaml.safe_load(yaml.safe_dump(base))   # 深拷贝
        d["amcl"]["ros__parameters"].update(over)
        out = os.path.join(HERE, "nav2_%s.yaml" % name)
        header = ("# 自动生成，请勿手改：AMCL 长距离动态场景对照（%s）\n"
                  "# 生成脚本: params/make_params.py；基线: %s\n"
                  "# 仅 amcl 段与本组维度不同，导航栈参数完全一致\n" % (name, BASE))
        with open(out, "w", encoding="utf-8") as f:
            f.write(header)
            yaml.safe_dump(d, f, allow_unicode=True, sort_keys=True)
        print("写出", out)


if __name__ == "__main__":
    main()
