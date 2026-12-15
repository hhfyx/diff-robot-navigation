#include "pathtrack_nav2/bspline_fit.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Dense>

namespace pathtrack_nav2
{

namespace
{
constexpr double kEps = 1e-12;

// Piegl & Tiller A2.1：定位 u 所在节点区间
int find_span(int n_ctrl, int p, double u, const std::vector<double> & U)
{
  const int m = n_ctrl + p;              // 最后一个节点下标
  if (u >= U[m]) {
    return m - p - 1;                    // = n_ctrl - 1
  }
  int low = p;
  int high = m;
  int mid = (low + high) / 2;
  while (u < U[mid] || u >= U[mid + 1]) {
    if (u < U[mid]) {
      high = mid;
    } else {
      low = mid;
    }
    mid = (low + high) / 2;
  }
  return mid;
}

// Piegl & Tiller A2.2：区间内非零基函数
void basis_funs(int span, double u, int p, const std::vector<double> & U,
                std::vector<double> & N)
{
  N.assign(static_cast<size_t>(p + 1), 0.0);
  N[0] = 1.0;
  std::vector<double> left(static_cast<size_t>(p + 1), 0.0);
  std::vector<double> right(static_cast<size_t>(p + 1), 0.0);
  for (int j = 1; j <= p; ++j) {
    left[static_cast<size_t>(j)] = u - U[static_cast<size_t>(span + 1 - j)];
    right[static_cast<size_t>(j)] = U[static_cast<size_t>(span + j)] - u;
    double saved = 0.0;
    for (int r = 0; r < j; ++r) {
      const double denom = right[static_cast<size_t>(r + 1)] +
        left[static_cast<size_t>(j - r)];
      const double temp = (std::abs(denom) > kEps) ?
        N[static_cast<size_t>(r)] / denom : 0.0;
      N[static_cast<size_t>(r)] =
        saved + right[static_cast<size_t>(r + 1)] * temp;
      saved = left[static_cast<size_t>(j - r)] * temp;
    }
    N[static_cast<size_t>(j)] = saved;
  }
}
}  // namespace

double wrap_angle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double polyline_length(const Polyline & xy)
{
  double total = 0.0;
  for (size_t i = 1; i < xy.size(); ++i) {
    total += std::hypot(xy[i][0] - xy[i - 1][0], xy[i][1] - xy[i - 1][1]);
  }
  return total;
}

std::vector<double> cumulative_s(const Polyline & xy)
{
  std::vector<double> s(xy.size(), 0.0);
  for (size_t i = 1; i < xy.size(); ++i) {
    s[i] = s[i - 1] +
      std::hypot(xy[i][0] - xy[i - 1][0], xy[i][1] - xy[i - 1][1]);
  }
  return s;
}

Polyline resample_arclength(const Polyline & xy, double step)
{
  if (xy.size() < 2) {
    return xy;
  }
  const std::vector<double> s = cumulative_s(xy);
  const double total = s.back();
  if (total < kEps) {
    return Polyline{xy.front(), xy.back()};
  }
  const size_t n = std::max<size_t>(2,
      static_cast<size_t>(std::ceil(total / step)) + 1);
  Polyline out;
  out.reserve(n);
  size_t seg = 0;
  for (size_t k = 0; k < n; ++k) {
    const double target = total * static_cast<double>(k) /
      static_cast<double>(n - 1);
    while (seg + 2 < xy.size() && s[seg + 1] < target) {
      ++seg;
    }
    const double seg_len = s[seg + 1] - s[seg];
    const double t = (seg_len > kEps) ? (target - s[seg]) / seg_len : 0.0;
    const auto & a = xy[seg];
    const auto & b = xy[seg + 1];
    out.push_back({a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])});
  }
  out.front() = xy.front();
  out.back() = xy.back();
  return out;
}

Polyline densify(const Polyline & pts, double step)
{
  if (pts.size() < 2 || step <= 0.0) {
    return pts;
  }
  Polyline out;
  out.push_back(pts.front());
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    const double len = std::hypot(pts[i + 1][0] - pts[i][0],
                                  pts[i + 1][1] - pts[i][1]);
    const int n = std::max(1, static_cast<int>(std::lround(len / step)));
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(n);
      out.push_back({pts[i][0] + t * (pts[i + 1][0] - pts[i][0]),
                     pts[i][1] + t * (pts[i + 1][1] - pts[i][1])});
    }
  }
  return out;
}

std::vector<double> point_headings(const Polyline & xy)
{
  std::vector<double> h(xy.size(), 0.0);
  if (xy.size() < 2) {
    return h;
  }
  for (size_t i = 0; i < xy.size(); ++i) {
    const size_t a = (i == 0) ? 0 : i - 1;
    const size_t b = (i + 1 >= xy.size()) ? xy.size() - 1 : i + 1;
    h[i] = std::atan2(xy[b][1] - xy[a][1], xy[b][0] - xy[a][0]);
  }
  return h;
}

std::vector<double> menger_curvature(const Polyline & xy)
{
  const size_t n = xy.size();
  std::vector<double> k(n, 0.0);
  if (n < 3) {
    return k;
  }
  for (size_t i = 1; i + 1 < n; ++i) {
    const auto & a = xy[i - 1];
    const auto & b = xy[i];
    const auto & c = xy[i + 1];
    const double ab = std::hypot(b[0] - a[0], b[1] - a[1]);
    const double bc = std::hypot(c[0] - b[0], c[1] - b[1]);
    const double ca = std::hypot(a[0] - c[0], a[1] - c[1]);
    const double cross = (b[0] - a[0]) * (c[1] - a[1]) -
      (b[1] - a[1]) * (c[0] - a[0]);
    const double denom = ab * bc * ca;
    k[i] = (denom > kEps) ? 2.0 * cross / denom : 0.0;
  }
  k.front() = k[1];
  k.back() = k[n - 2];
  return k;
}

double max_deviation(const Polyline & curve, const Polyline & ref,
                     double ref_step)
{
  if (curve.empty() || ref.empty()) {
    return 0.0;
  }
  const Polyline dense_ref = resample_arclength(ref, ref_step);
  double worst = 0.0;
  for (const auto & p : curve) {
    double best = 1e18;
    for (const auto & q : dense_ref) {
      const double d2 = (p[0] - q[0]) * (p[0] - q[0]) +
        (p[1] - q[1]) * (p[1] - q[1]);
      if (d2 < best) {
        best = d2;
      }
    }
    worst = std::max(worst, std::sqrt(best));
  }
  return worst;
}

Polyline fit_cubic_bspline(const Polyline & pts, double lambda, double step,
                           double endpoint_weight)
{
  // 去重（相邻重合点会让弦长参数退化）
  Polyline data;
  data.reserve(pts.size());
  for (const auto & p : pts) {
    if (data.empty() ||
      std::hypot(p[0] - data.back()[0], p[1] - data.back()[1]) > 1e-9)
    {
      data.push_back(p);
    }
  }
  if (data.size() < 4) {
    return resample_arclength(data, step);
  }

  const int p = 3;
  const int n = static_cast<int>(data.size());   // 数据点 = 控制点数

  // 弦长参数
  std::vector<double> u(static_cast<size_t>(n), 0.0);
  for (int i = 1; i < n; ++i) {
    u[static_cast<size_t>(i)] = u[static_cast<size_t>(i - 1)] +
      std::hypot(data[static_cast<size_t>(i)][0] -
      data[static_cast<size_t>(i - 1)][0],
      data[static_cast<size_t>(i)][1] -
      data[static_cast<size_t>(i - 1)][1]);
  }
  const double total = u.back();
  if (total < kEps) {
    return resample_arclength(data, step);
  }
  for (auto & v : u) {
    v /= total;
  }
  u.back() = 1.0;

  // 夹紧节点向量，内部节点用 Piegl & Tiller A9.8 的平均法
  std::vector<double> U(static_cast<size_t>(n + p + 1), 0.0);
  for (int i = 0; i <= p; ++i) {
    U[static_cast<size_t>(i)] = 0.0;
    U[static_cast<size_t>(n + i)] = 1.0;
  }
  for (int j = 1; j <= n - p - 1; ++j) {
    double acc = 0.0;
    for (int i = j; i <= j + p - 1; ++i) {
      acc += u[static_cast<size_t>(i)];
    }
    U[static_cast<size_t>(j + p)] = acc / static_cast<double>(p);
  }

  // 设计矩阵与权重
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n, n);
  Eigen::VectorXd w = Eigen::VectorXd::Ones(n);
  w[0] = endpoint_weight;
  w[n - 1] = endpoint_weight;
  std::vector<double> N;
  for (int i = 0; i < n; ++i) {
    const int span = find_span(n, p, u[static_cast<size_t>(i)], U);
    basis_funs(span, u[static_cast<size_t>(i)], p, U, N);
    for (int k = 0; k <= p; ++k) {
      const int col = span - p + k;
      if (col >= 0 && col < n) {
        A(i, col) += N[static_cast<size_t>(k)];
      }
    }
  }

  // 二阶差分正则矩阵 D2（(n-2) x n）
  Eigen::MatrixXd D2 = Eigen::MatrixXd::Zero(std::max(n - 2, 0), n);
  for (int j = 1; j <= n - 2; ++j) {
    D2(j - 1, j - 1) = 1.0;
    D2(j - 1, j) = -2.0;
    D2(j - 1, j + 1) = 1.0;
  }

  Eigen::MatrixXd AtW2A = A.transpose() * w.asDiagonal() * A;
  Eigen::MatrixXd M = AtW2A + lambda * (D2.transpose() * D2);

  Eigen::MatrixXd D = Eigen::MatrixXd::Zero(n, 2);
  for (int i = 0; i < n; ++i) {
    D(i, 0) = data[static_cast<size_t>(i)][0];
    D(i, 1) = data[static_cast<size_t>(i)][1];
  }
  Eigen::MatrixXd rhs = A.transpose() * w.asDiagonal() * D;

  // 端点固定：P_0 = d_0，P_{n-1} = d_{n-1}
  const int n_free = n - 2;
  Eigen::MatrixXd P = Eigen::MatrixXd::Zero(n, 2);
  P.row(0) = D.row(0);
  P.row(n - 1) = D.row(n - 1);
  Eigen::MatrixXd Mff = M.block(1, 1, n_free, n_free);
  Eigen::MatrixXd rhs_f = rhs.block(1, 0, n_free, 2) -
    M.block(1, 0, n_free, 1) * P.row(0) -
    M.block(1, n - 1, n_free, 1) * P.row(n - 1);

  Eigen::LDLT<Eigen::MatrixXd> solver(Mff);
  Eigen::MatrixXd P_free;
  if (solver.info() == Eigen::Success) {
    P_free = solver.solve(rhs_f);
  }
  if (solver.info() != Eigen::Success || !P_free.allFinite()) {
    return resample_arclength(data, step);
  }
  P.block(1, 0, n_free, 2) = P_free;

  // 直接在样条上按弧长求点：先用细采样建立 (u, s) 表，再对每个目标弧长定位参数
  // 并重新求值。若先细采样成折线再线性插值，1 cm 重采样会继承毫米级弦线的
  // 航向台阶，曲率噪声会被误判成 C2 断点（2026-12-15 实测）。
  auto eval_point = [&](double uu, Pt2 & out_pt) {
      const int span = find_span(n, p, uu, U);
      basis_funs(span, uu, p, U, N);
      double x = 0.0;
      double y = 0.0;
      for (int i = 0; i <= p; ++i) {
        const int col = span - p + i;
        if (col >= 0 && col < n) {
          x += N[static_cast<size_t>(i)] * P(col, 0);
          y += N[static_cast<size_t>(i)] * P(col, 1);
        }
      }
      out_pt = {x, y};
    };

  const double data_len = polyline_length(data);
  const int kTable = static_cast<int>(std::clamp(
    data_len / 0.001, 4000.0, 80000.0));
  std::vector<double> table_s(static_cast<size_t>(kTable), 0.0);
  Pt2 prev{};
  Pt2 curr{};
  for (int k = 0; k < kTable; ++k) {
    const double uu = static_cast<double>(k) /
      static_cast<double>(kTable - 1);
    eval_point(uu, curr);
    if (k > 0) {
      table_s[static_cast<size_t>(k)] = table_s[static_cast<size_t>(k - 1)] +
        std::hypot(curr[0] - prev[0], curr[1] - prev[1]);
    }
    prev = curr;
  }
  const double total_len = table_s.back();
  if (total_len < kEps) {
    return data;
  }

  const size_t n_out = std::max<size_t>(2,
      static_cast<size_t>(std::ceil(total_len / step)) + 1);
  Polyline out;
  out.reserve(n_out);
  size_t seg = 0;
  for (size_t j = 0; j < n_out; ++j) {
    const double target = total_len * static_cast<double>(j) /
      static_cast<double>(n_out - 1);
    while (seg + 2 < static_cast<size_t>(kTable) && table_s[seg + 1] < target) {
      ++seg;
    }
    const double seg_len = table_s[seg + 1] - table_s[seg];
    const double t = (seg_len > kEps) ? (target - table_s[seg]) / seg_len : 0.0;
    const double uu = (static_cast<double>(seg) + t) /
      static_cast<double>(kTable - 1);
    Pt2 pt{};
    eval_point(uu, pt);
    out.push_back(pt);
  }
  out.front() = data.front();
  out.back() = data.back();
  return out;
}

}  // namespace pathtrack_nav2
