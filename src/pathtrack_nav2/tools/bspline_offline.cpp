// 离线对照工具：读取折线 CSV（每行 x,y），按同一组 lambda 候选做三次 B 样条拟合，
// 打印每个候选的几何指标，并把"无碰撞约束下最大曲率最小"的可行解写入 out.csv。
// 不依赖 ROS，用于把 C++ 实现与仓库 diffbot_pathtrack 的 Python 实现做对照。
//
// 用法: bspline_offline <in.csv> <out.csv> <dense_step>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "pathtrack_nav2/bspline_fit.hpp"

using pathtrack_nav2::Polyline;

namespace
{
const double kMaxCurvature = 4.0;
const double kMaxDeviation = 0.08;
const double kControlStep = 0.40;
const double kEndpointWeight = 30.0;
const std::vector<double> kLambdas = {
  0.0, 1.0e-6, 1.0e-5, 1.0e-4, 3.0e-4, 1.0e-3, 3.0e-3, 1.0e-2};

Polyline readPoints(const std::string & path)
{
  Polyline pts;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    double x = 0.0;
    double y = 0.0;
    if (std::sscanf(line.c_str(), "%lf,%lf", &x, &y) == 2) {
      pts.push_back({x, y});
    }
  }
  return pts;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 4) {
    std::cerr << "用法: bspline_offline <in.csv> <out.csv> <dense_step>\n";
    return 1;
  }
  const std::string in_path = argv[1];
  const std::string out_path = argv[2];
  const double step = std::atof(argv[3]);

  const Polyline nodes = readPoints(in_path);
  if (nodes.size() < 3) {
    std::cerr << "输入点不足: " << nodes.size() << "\n";
    return 2;
  }
  const Polyline ctrl = pathtrack_nav2::densify(nodes, kControlStep);

  std::printf("lambda,max_curvature,deviation,length,feasible\n");
  const Polyline * best = nullptr;
  Polyline best_curve;
  double best_kappa = 1e9;
  double best_lambda = -1.0;
  Polyline fallback_curve;
  double fallback_dev = 1e9;
  double fallback_lambda = -1.0;

  for (double lambda : kLambdas) {
    Polyline curve = pathtrack_nav2::fit_cubic_bspline(
      ctrl, lambda, step, kEndpointWeight);
    const auto kappa = pathtrack_nav2::menger_curvature(curve);
    double kmax = 0.0;
    for (double k : kappa) {
      kmax = std::max(kmax, std::abs(k));
    }
    const double dev = pathtrack_nav2::max_deviation(curve, nodes, 0.05);
    const double len = pathtrack_nav2::polyline_length(curve);
    const bool feasible = kmax <= kMaxCurvature && dev <= kMaxDeviation;
    std::printf("%.6g,%.6f,%.6f,%.4f,%d\n", lambda, kmax, dev, len,
      feasible ? 1 : 0);
    if (feasible && kmax < best_kappa) {
      best_kappa = kmax;
      best_lambda = lambda;
      best_curve = curve;
      best = &best_curve;
    }
    if (dev < fallback_dev) {
      fallback_dev = dev;
      fallback_lambda = lambda;
      fallback_curve = std::move(curve);
    }
  }

  const Polyline & chosen = best ? *best : fallback_curve;
  const double chosen_lambda = best ? best_lambda : fallback_lambda;
  std::cerr << "选中 lambda=" << chosen_lambda << "（可行=" << (best ? 1 : 0)
            << "）\n";
  std::ofstream out(out_path);
  out.precision(12);
  for (const auto & p : chosen) {
    out << p[0] << "," << p[1] << "\n";
  }
  return 0;
}
