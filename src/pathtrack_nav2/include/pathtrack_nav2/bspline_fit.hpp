// 三次 B 样条拟合的核心数学，不依赖 ROS，供插件与离线对照工具共用。
//
// 与仓库 diffbot_pathtrack/diffbot_pathtrack/smoothers.py 的 BSplineSmoother 对应：
//   Python: scipy.interpolate.splprep(s = delta^2 * n, w，端点权重 30)
//   C++   : 同一组控制点上的三次 B 样条最小二乘，加二阶差分 Tikhonov 正则
//           min_P  Σ w_i |C(u_i; P) - p_i|^2 + lambda Σ |P_{j-1} - 2 P_j + P_{j+1}|^2
// 两者都不改变端点、都只在"偏离 / 曲率 / 碰撞"约束内取最平滑解；
// 正则强度的语义不同（delta vs lambda），故由插件按 lambda 候选网格搜索，
// 一致性由 tools/parity_check.py 在同一输入折线上做几何指标对照。

#ifndef PATHTRACK_NAV2__BSPLINE_FIT_HPP_
#define PATHTRACK_NAV2__BSPLINE_FIT_HPP_

#include <array>
#include <vector>

namespace pathtrack_nav2
{

using Pt2 = std::array<double, 2>;
using Polyline = std::vector<Pt2>;

double wrap_angle(double a);

double polyline_length(const Polyline & xy);
std::vector<double> cumulative_s(const Polyline & xy);

// 按固定弧长重采样，首尾点与输入一致
Polyline resample_arclength(const Polyline & xy, double step);

// 按固定间距沿折线加密（保留全部原顶点），与 Python 的 bspline_control_step 同义
Polyline densify(const Polyline & pts, double step);

std::vector<double> point_headings(const Polyline & xy);

// 三点外接圆曲率（有符号，左正右负），端点复制相邻值
std::vector<double> menger_curvature(const Polyline & xy);

// 曲线采样点到参考折线的最小距离的最大值（参考折线先按 ref_step 稠密化）
double max_deviation(const Polyline & curve, const Polyline & ref,
                     double ref_step = 0.05);

// 对控制点 pts 做三次 B 样条拟合，返回按 step 弧长重采样的曲线
Polyline fit_cubic_bspline(const Polyline & pts, double lambda, double step,
                           double endpoint_weight = 30.0);

}  // namespace pathtrack_nav2

#endif  // PATHTRACK_NAV2__BSPLINE_FIT_HPP_
