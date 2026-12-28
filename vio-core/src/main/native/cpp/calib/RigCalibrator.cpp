/*
 * Copyright (C) Photon Vision.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "vio/calib/RigCalibrator.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <opencv2/calib3d.hpp>

namespace vio {
namespace {

using Mat3x6 = Eigen::Matrix<double, 3, 6>;
using Mat2x6 = Eigen::Matrix<double, 2, 6>;
using Mat2x3 = Eigen::Matrix<double, 2, 3>;
using Vec2 = Eigen::Vector2d;

// What a corner is worth, before the residuals say how good they really are
constexpr double kPixelSigma = 0.3;
constexpr double kPixelFloor = 0.1;
constexpr double kMaxViewRms = 1.5;  // px
constexpr double kHuber = 3.0;       // sigmas

constexpr int64_t kMaxImuGap_ns = 50'000'000;
constexpr double kMaxLink_s = 0.3;
constexpr double kMaxTimeOffset = 0.1;  // s, as Eskf's
constexpr size_t kMaxImuSolveViews = 1500;
constexpr size_t kMaxStereoViews = 150;

double Huber(double r, double k) { return r <= k ? 1.0 : k / r; }

double Median(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

// d(point in the camera)/d(right perturbation of the camera's pose)
Mat3x6 PointJacobian(const Vec3& p) {
  Mat3x6 J;
  J.leftCols<3>() = Hat(p);
  J.rightCols<3>() = -Mat3::Identity();
  return J;
}

Mat2x3 ProjectionJacobian(const Vec3& p) {
  const double z = 1.0 / p.z();
  Mat2x3 J;
  J << z, 0.0, -p.x() * z * z, 0.0, z, -p.y() * z * z;
  return J;
}

Vec2 Project(const Vec3& p) { return {p.x() / p.z(), p.y() / p.z()}; }

double Focal(const RigCamera& c) {
  return 0.5 * (c.intrinsics[0] + c.intrinsics[1]);
}

void Check(const RigCamera& c) {
  if (c.intrinsics.size() != 4 || !(c.intrinsics[0] > 0) ||
      !(c.intrinsics[1] > 0)) {
    throw std::invalid_argument("a camera needs four intrinsics");
  }
}

// --- IMU ---------------------------------------------------------------------

using Mat9 = Eigen::Matrix<double, 9, 9>;
using Vec9 = Eigen::Matrix<double, 9, 1>;

// What a device gets wrong besides its biases, as fractions and rad: gyro
// scale, gyro alignment to the accelerometer, accelerometer scale
using DeviceErrors = Eigen::Matrix<double, 9, 1>;

Vec3 CorrectGyro(const DeviceErrors& e, const Vec3& w) {
  return w - e.head<3>().cwiseProduct(w) - e.segment<3>(3).cross(w);
}
Vec3 CorrectAccel(const DeviceErrors& e, const Vec3& a) {
  return a - e.tail<3>().cwiseProduct(a);
}

// The motion between two times by the IMU alone (Forster et al.), for given
// biases and device errors, and how it changes with them (`bias`: gyro bias,
// accel bias, device errors). Order: rotation, velocity, position.
struct Preintegrated {
  bool valid = false;
  double dt = 0.0;
  Mat3 dR = Mat3::Identity();
  Vec3 dv = Vec3::Zero(), dp = Vec3::Zero();
  Eigen::Matrix<double, 9, 15> bias = Eigen::Matrix<double, 9, 15>::Zero();
  Mat9 sqrt_information = Mat9::Zero();
};

// The readings at a time, between the two around it. False across a gap.
bool Interpolate(const std::vector<ImuSample>& imu, int64_t t, size_t* after,
                 Vec3* gyro, Vec3* accel) {
  const auto it = std::lower_bound(
      imu.begin(), imu.end(), t,
      [](const ImuSample& s, int64_t v) { return s.timestamp_ns < v; });
  if (it == imu.end()) return false;
  *after = static_cast<size_t>(it - imu.begin());
  if (it->timestamp_ns == t) {
    *gyro = it->gyro;
    *accel = it->accel;
    ++*after;
    return true;
  }
  if (it == imu.begin()) return false;
  const ImuSample &a = *(it - 1), &b = *it;
  const int64_t span = b.timestamp_ns - a.timestamp_ns;
  if (span > kMaxImuGap_ns) return false;
  const double f = static_cast<double>(t - a.timestamp_ns) / span;
  *gyro = a.gyro + f * (b.gyro - a.gyro);
  *accel = a.accel + f * (b.accel - a.accel);
  return true;
}

Preintegrated Preintegrate(const std::vector<ImuSample>& imu, int64_t from,
                           int64_t to, const Vec3& bg, const Vec3& ba,
                           const DeviceErrors& errors, const ImuModel& model,
                           double noise_scale) {
  Preintegrated out;
  Vec3 w0, a0, w_end, a_end;
  size_t next, end;
  if (to <= from || !Interpolate(imu, from, &next, &w0, &a0) ||
      !Interpolate(imu, to, &end, &w_end, &a_end)) {
    return out;
  }
  const double sg = model.gyro_noise_density * noise_scale;
  const double sa = model.accel_noise_density * noise_scale;
  Mat9 P = Mat9::Zero();
  int64_t t0 = from;
  while (t0 < to) {
    const bool last = next >= imu.size() || imu[next].timestamp_ns >= to;
    const int64_t t1 = last ? to : imu[next].timestamp_ns;
    if (t1 - t0 > kMaxImuGap_ns) return out;
    const Vec3 w1 = last ? w_end : imu[next].gyro;
    const Vec3 a1 = last ? a_end : imu[next].accel;
    const double dt = (t1 - t0) * 1e-9;
    const Vec3 raw_w = 0.5 * (w0 + w1), raw_a = 0.5 * (a0 + a1);
    const Vec3 w = CorrectGyro(errors, raw_w) - bg;
    const Mat3 half = ExpSO3(0.5 * dt * w);
    const Mat3 step = ExpSO3(dt * w);
    const Mat3 R = out.dR * half;  // midway
    const Vec3 a = CorrectAccel(errors, raw_a) - ba;
    const Vec3 acc = R * a;

    Mat9 F = Mat9::Identity();
    F.block<3, 3>(0, 0) = step.transpose();
    F.block<3, 3>(3, 0) = -R * Hat(a) * dt;
    F.block<3, 3>(6, 0) = 0.5 * dt * F.block<3, 3>(3, 0);
    F.block<3, 3>(6, 3) = dt * Mat3::Identity();
    Eigen::Matrix<double, 9, 6> G = Eigen::Matrix<double, 9, 6>::Zero();
    G.block<3, 3>(0, 0) = -dt * Mat3::Identity();
    G.block<3, 3>(3, 0) = 0.5 * dt * dt * R * Hat(a);
    G.block<3, 3>(3, 3) = -dt * R;
    G.block<3, 3>(6, 3) = -0.5 * dt * dt * R;
    // The errors add to the readings as the biases do
    Eigen::Matrix<double, 6, 15> in = Eigen::Matrix<double, 6, 15>::Zero();
    in.leftCols<6>().setIdentity();
    in.block<3, 3>(0, 6) = raw_w.asDiagonal();
    in.block<3, 3>(0, 9) = -Hat(raw_w);
    in.block<3, 3>(3, 12) = raw_a.asDiagonal();
    out.bias = F * out.bias + G * in;
    Eigen::Matrix<double, 6, 1> q;
    q << Vec3::Constant(sg * sg / dt), Vec3::Constant(sa * sa / dt);
    P = F * P * F.transpose() + G * q.asDiagonal() * G.transpose();

    out.dp += out.dv * dt + 0.5 * dt * dt * acc;
    out.dv += dt * acc;
    out.dR = out.dR * step;
    out.dt += dt;
    t0 = t1;
    w0 = w1;
    a0 = a1;
    ++next;
  }
  // What the noise densities leave out: scale errors, interpolation
  Vec9 floor;
  floor << Vec3::Constant(1e-5), Vec3::Constant(1e-3), Vec3::Constant(1e-5);
  P.diagonal() += floor.cwiseAbs2();
  const Mat9 info = P.ldlt().solve(Mat9::Identity());
  out.sqrt_information =
      Mat9(0.5 * (info + info.transpose())).llt().matrixU();
  out.valid = true;
  return out;
}

// The unknowns shared by all views
constexpr int kG = 25;
enum Global { kX = 0, kTd = 6, kBg = 7, kBa = 10, kUp = 13, kErrors = 16 };
// One view's: right perturbation of the IMU's pose on the board, velocity
constexpr int kS = 9;

struct Shared {
  Pose X = Pose::Identity();  // T_imu_camera
  double td = 0.0;
  Vec3 bg = Vec3::Zero(), ba = Vec3::Zero(), g = Vec3::Zero();
  DeviceErrors errors = DeviceErrors::Zero();

  Shared Plus(const Eigen::Matrix<double, kG, 1>& d) const {
    Shared o = *this;
    o.X = X * ExpSE3(d.segment<6>(kX));
    o.td += d[kTd];
    o.bg += d.segment<3>(kBg);
    o.ba += d.segment<3>(kBa);
    o.g += d.segment<3>(kUp);
    o.errors += d.segment<9>(kErrors);
    return o;
  }
};

struct State {
  Pose T = Pose::Identity();  // T_board_imu
  Vec3 v = Vec3::Zero();      // in the board's frame

  State Plus(const Vec9& d) const {
    State o;
    o.T = T * ExpSE3(d.head<6>());
    o.v = v + d.tail<3>();
    return o;
  }
};

struct Measurement {
  int64_t stamp_ns = 0;
  Pose T_board_camera = Pose::Identity();
  Mat6 sqrt_information = Mat6::Zero();
};

// Everything at the current linearization point: `links[k]` joins view k to
// k + 1. States are at stamp + td0; `shared.td` is what is left beyond td0.
struct Problem {
  const std::vector<ImuSample>& imu;
  const std::vector<Measurement>& views;
  const RigCalibrator::Options& options;
  double td0 = 0.0;
  Vec3 bg0 = Vec3::Zero(), ba0 = Vec3::Zero();
  DeviceErrors errors0 = DeviceErrors::Zero();
  std::vector<Preintegrated> links{};
  // Gyro and accel at the states, without device errors
  std::vector<std::pair<Vec3, Vec3>> readings{};
  double huber = std::numeric_limits<double>::infinity();

  int64_t Time(size_t k) const {
    return views[k].stamp_ns + std::llround(td0 * 1e9);
  }

  void Linearize(double td, const Shared& g) {
    td0 = td;
    bg0 = g.bg;
    ba0 = g.ba;
    errors0 = g.errors;
    links.assign(views.size() - 1, {});
    readings.assign(views.size(), {Vec3::Zero(), Vec3::Zero()});
    for (size_t k = 0; k < views.size(); ++k) {
      size_t after;
      Vec3 w, a;
      if (Interpolate(imu, Time(k), &after, &w, &a)) {
        readings[k] = {CorrectGyro(errors0, w), CorrectAccel(errors0, a)};
      }
      if (k + 1 < views.size() &&
          views[k + 1].stamp_ns - views[k].stamp_ns <= kMaxLink_s * 1e9) {
        links[k] = Preintegrate(imu, Time(k), Time(k + 1), bg0, ba0, errors0,
                                options.imu, options.imu_noise_scale);
      }
    }
  }

  // Not whitened
  Vec6 VisionResidual(size_t k, const State& s, const Shared& g) const {
    Vec6 xi;
    xi << (readings[k].first - g.bg) * g.td,
        s.T.linear().transpose() * s.v * g.td;
    return LogSE3(views[k].T_board_camera.inverse() * s.T * ExpSE3(xi) * g.X);
  }

  Vec9 ImuResidual(size_t k, const State& a, const State& b,
                   const Shared& g) const {
    const Preintegrated& m = links[k];
    Eigen::Matrix<double, 15, 1> db;
    db << g.bg - bg0, g.ba - ba0, g.errors - errors0;
    const Vec9 c = m.bias * db;
    const Mat3 Rt = a.T.linear().transpose();
    Vec9 r;
    r.head<3>() = LogSO3((m.dR * ExpSO3(c.head<3>())).transpose() * Rt *
                         b.T.linear());
    r.segment<3>(3) =
        Rt * (b.v - a.v - g.g * m.dt) - (m.dv + c.segment<3>(3));
    r.tail<3>() = Rt * (b.T.translation() - a.T.translation() - a.v * m.dt -
                        0.5 * m.dt * m.dt * g.g) -
                  (m.dp + c.tail<3>());
    return r;
  }

  Eigen::Matrix<double, kG, 1> PriorResidual(const Shared& g) const {
    Eigen::Matrix<double, kG, 1> r;
    const Vec6 x = LogSE3(options.T_imu_left.inverse() * g.X);
    r.segment<3>(0) = x.head<3>() / options.prior_rotation_sigma;
    r.segment<3>(3) = x.tail<3>() / options.prior_position_sigma;
    r[kTd] = (td0 + g.td) / options.prior_time_offset_sigma;
    r.segment<3>(kBg) = g.bg / 0.1;
    r.segment<3>(kBa) = g.ba / 0.5;
    // Only its length is known
    r.segment<3>(kUp) = Vec3((g.g.norm() - kGravity) / 1e-3, 0, 0);
    // A device without such an error still needs a sigma
    auto sigma = [](double v) { return std::max(v, 1e-5); };
    const ImuModel& m = options.imu;
    r.segment<3>(kErrors) = g.errors.head<3>() / sigma(m.gyro_scale_error);
    r.segment<3>(kErrors + 3) =
        g.errors.segment<3>(3) / sigma(m.gyro_misalignment);
    r.segment<3>(kErrors + 6) = g.errors.tail<3>() / sigma(m.accel_scale_error);
    return r;
  }

  static double Loss(double r, double k) {
    return r <= k ? 0.5 * r * r : k * (r - 0.5 * k);
  }

  double Cost(const std::vector<State>& s, const Shared& g) const {
    double c = 0.5 * PriorResidual(g).squaredNorm();
    for (size_t k = 0; k < views.size(); ++k) {
      c += Loss((views[k].sqrt_information * VisionResidual(k, s[k], g)).norm(),
                huber);
      c += 0.5 * s[k].v.squaredNorm() / 25.0;
      if (k + 1 < views.size() && links[k].valid) {
        c += 0.5 * (links[k].sqrt_information *
                    ImuResidual(k, s[k], s[k + 1], g))
                       .squaredNorm();
      }
    }
    return c;
  }
};

// d f / d x at x = 0, by central differences
template <int R, int N, typename F>
Eigen::Matrix<double, R, N> Numeric(F&& f) {
  constexpr double h = 1e-5;
  Eigen::Matrix<double, R, N> J;
  for (int i = 0; i < N; ++i) {
    Eigen::Matrix<double, N, 1> d = Eigen::Matrix<double, N, 1>::Zero();
    d[i] = h;
    const Eigen::Matrix<double, R, 1> a = f(d);
    d[i] = -h;
    J.col(i) = (a - f(d)) / (2.0 * h);
  }
  return J;
}

using MatG = Eigen::Matrix<double, kG, kG>;
using VecG = Eigen::Matrix<double, kG, 1>;
using MatSG = Eigen::Matrix<double, kS, kG>;

// The normal equations: each view's block is tied to the next one's and to
// the shared unknowns, so eliminating view by view takes linear time
struct NormalEquations {
  std::vector<Mat9> D, B;  // diagonal; to the next view
  std::vector<MatSG> E;    // to the shared unknowns
  std::vector<Vec9> b;
  MatG S = MatG::Zero();
  VecG c = VecG::Zero();

  void Build(const Problem& p, const std::vector<State>& s, const Shared& g) {
    const size_t n = s.size();
    D.assign(n, Mat9::Zero());
    B.assign(n, Mat9::Zero());
    E.assign(n, MatSG::Zero());
    b.assign(n, Vec9::Zero());
    const VecG r0 = p.PriorResidual(g);
    const MatG J0 = Numeric<kG, kG>(
        [&](const VecG& d) { return p.PriorResidual(g.Plus(d)); });
    S = J0.transpose() * J0;
    c = -J0.transpose() * r0;
    for (size_t k = 0; k < n; ++k) {
      const Mat6& L = p.views[k].sqrt_information;
      const Vec6 r = L * p.VisionResidual(k, s[k], g);
      const double w = Huber(r.norm(), p.huber);
      const Eigen::Matrix<double, 6, kS> Js =
          L * Numeric<6, kS>([&](const Vec9& d) {
            return p.VisionResidual(k, s[k].Plus(d), g);
          });
      const Eigen::Matrix<double, 6, kG> Jg =
          L * Numeric<6, kG>([&](const VecG& d) {
            return p.VisionResidual(k, s[k], g.Plus(d));
          });
      D[k] += w * Js.transpose() * Js;
      E[k] += w * Js.transpose() * Jg;
      b[k] -= w * Js.transpose() * r;
      S += w * Jg.transpose() * Jg;
      c -= w * Jg.transpose() * r;
      D[k].bottomRightCorner<3, 3>() += Mat3::Identity() / 25.0;
      b[k].tail<3>() -= s[k].v / 25.0;
      if (k + 1 >= n || !p.links[k].valid) continue;
      const Mat9& W = p.links[k].sqrt_information;
      const Vec9 q = W * p.ImuResidual(k, s[k], s[k + 1], g);
      const Mat9 Ja = W * Numeric<9, 9>([&](const Vec9& d) {
                        return p.ImuResidual(k, s[k].Plus(d), s[k + 1], g);
                      });
      const Mat9 Jb = W * Numeric<9, 9>([&](const Vec9& d) {
                        return p.ImuResidual(k, s[k], s[k + 1].Plus(d), g);
                      });
      const Eigen::Matrix<double, 9, kG> Jc =
          W * Numeric<9, kG>([&](const VecG& d) {
            return p.ImuResidual(k, s[k], s[k + 1], g.Plus(d));
          });
      D[k] += Ja.transpose() * Ja;
      D[k + 1] += Jb.transpose() * Jb;
      B[k] += Ja.transpose() * Jb;
      E[k] += Ja.transpose() * Jc;
      E[k + 1] += Jb.transpose() * Jc;
      S += Jc.transpose() * Jc;
      b[k] -= Ja.transpose() * q;
      b[k + 1] -= Jb.transpose() * q;
      c -= Jc.transpose() * q;
    }
  }

  // Levenberg-Marquardt step. `covariance`: of the shared unknowns (for
  // lambda = 0). False if the equations aren't positive definite.
  bool Solve(double lambda, std::vector<Vec9>* ds, VecG* dg,
             MatG* covariance = nullptr) const {
    const size_t n = D.size();
    std::vector<Eigen::LLT<Mat9>> llt(n);
    std::vector<MatSG> e = E;
    std::vector<Vec9> r = b;
    MatG s = S;
    s.diagonal() *= 1.0 + lambda;
    VecG rg = c;
    Mat9 carry = Mat9::Zero();
    for (size_t k = 0; k < n; ++k) {
      Mat9 d = D[k];
      d.diagonal() *= 1.0 + lambda;
      d -= carry;
      llt[k].compute(d);
      if (llt[k].info() != Eigen::Success) return false;
      const MatSG de = llt[k].solve(e[k]);
      const Vec9 dr = llt[k].solve(r[k]);
      s -= e[k].transpose() * de;
      rg -= e[k].transpose() * dr;
      if (k + 1 < n) {
        carry = B[k].transpose() * llt[k].solve(B[k]);
        e[k + 1] -= B[k].transpose() * de;
        r[k + 1] -= B[k].transpose() * dr;
      }
    }
    const Eigen::LLT<MatG> shared(MatG(0.5 * (s + s.transpose())));
    if (shared.info() != Eigen::Success) return false;
    if (covariance) *covariance = shared.solve(MatG::Identity());
    *dg = shared.solve(rg);
    ds->assign(n, Vec9::Zero());
    for (size_t k = n; k-- > 0;) {
      Vec9 v = r[k] - e[k] * *dg;
      if (k + 1 < n) v -= B[k] * (*ds)[k + 1];
      (*ds)[k] = llt[k].solve(v);
    }
    return dg->allFinite();
  }
};

// The camera's rotation in the IMU's frame, the gyro's bias and the time
// offset from turn rates alone, to start from
void AlignRates(const std::vector<ImuSample>& imu,
                const std::vector<Measurement>& views,
                const RigCalibrator::Options& o, Mat3* R, Vec3* bg,
                double* td) {
  struct Fit {
    Mat3 R;
    Vec3 bg;
    double cost;
  };
  auto fit = [&](double offset) -> std::optional<Fit> {
    std::vector<std::pair<Vec3, Vec3>> rates;  // camera, IMU
    const int64_t shift = std::llround(offset * 1e9);
    for (size_t k = 0; k + 1 < views.size(); ++k) {
      const int64_t a = views[k].stamp_ns, b = views[k + 1].stamp_ns;
      if (b - a > kMaxLink_s * 1e9) continue;
      const Preintegrated m =
          Preintegrate(imu, a + shift, b + shift, Vec3::Zero(), Vec3::Zero(),
                       DeviceErrors::Zero(), o.imu, o.imu_noise_scale);
      if (!m.valid) continue;
      rates.emplace_back(
          LogSO3(views[k].T_board_camera.linear().transpose() *
                 views[k + 1].T_board_camera.linear()) /
              m.dt,
          LogSO3(m.dR) / m.dt);
    }
    if (rates.size() < 10) return std::nullopt;
    std::vector<double> weight(rates.size(), 1.0);
    Fit f;
    for (int pass = 0; pass < 5; ++pass) {
      Vec3 mc = Vec3::Zero(), mi = Vec3::Zero();
      double sum = 0.0;
      for (size_t i = 0; i < rates.size(); ++i) {
        mc += weight[i] * rates[i].first;
        mi += weight[i] * rates[i].second;
        sum += weight[i];
      }
      mc /= sum;
      mi /= sum;
      // Wahba's problem; the prior counts as rotated unit vectors
      const double sigma = 0.05;  // rad/s
      Mat3 B = o.T_imu_left.linear() * (sigma * sigma) /
               (o.prior_rotation_sigma * o.prior_rotation_sigma);
      for (size_t i = 0; i < rates.size(); ++i) {
        B += weight[i] * (rates[i].second - mi) *
             (rates[i].first - mc).transpose();
      }
      f.R = ClosestRotation(B);
      f.bg = mi - f.R * mc;
      std::vector<double> e(rates.size());
      for (size_t i = 0; i < rates.size(); ++i) {
        e[i] = (rates[i].second - f.R * rates[i].first - f.bg).norm();
      }
      const double k = std::max(1e-6, 2.0 * Median(e));
      f.cost = 0.0;
      for (size_t i = 0; i < e.size(); ++i) {
        weight[i] = Huber(e[i], k);
        f.cost += std::min(e[i], k) * std::min(e[i], k);
      }
      f.cost /= static_cast<double>(e.size());
    }
    return f;
  };
  auto best = fit(0.0);
  *td = 0.0;
  if (!best) return;
  // Small motions fit any offset: take one only if it clearly helps
  const double at_zero = best->cost;
  for (int i = -20; i <= 20; ++i) {
    const double offset = 0.005 * i;
    const auto f = fit(offset);
    if (f && f->cost < best->cost && f->cost < 0.9 * at_zero) {
      best = f;
      *td = offset;
    }
  }
  *R = best->R;
  *bg = best->bg;
}

}  // namespace

RigCalibrator::RigCalibrator(const Options& options) : options_(options) {
  Check(options.left);
  Check(options.right);
  const RigBoard& b = options.board;
  if (b.width < 3 || b.height < 3 || !(b.square_m > 0)) {
    throw std::invalid_argument("the board needs 3 x 3 squares or more");
  }
}

std::optional<RigCalibrator::View> RigCalibrator::MakeView(
    int64_t stamp_ns, const RigCamera& camera,
    const BoardCorners& corners) const {
  const int columns = options_.board.width - 1;
  const int count = columns * (options_.board.height - 1);
  if (corners.ids.size() != corners.pixels.size() ||
      corners.ids.size() < static_cast<size_t>(kMinCorners)) {
    return std::nullopt;
  }
  const auto& k = camera.intrinsics;
  const cv::Matx33d K(k[0], 0, k[2], 0, k[1], k[3], 0, 0, 1);
  std::vector<cv::Point2d> seen;
  if (camera.distortion.empty()) {
    cv::undistortPoints(corners.pixels, seen, K, cv::noArray());
  } else {
    cv::undistortPoints(corners.pixels, seen, K, camera.distortion);
  }
  View v;
  v.stamp_ns = stamp_ns;
  std::vector<cv::Point3d> board;
  int row0 = count, row1 = -1, column0 = count, column1 = -1;
  for (size_t i = 0; i < seen.size(); ++i) {
    const int id = corners.ids[i];
    if (id < 0 || id >= count) return std::nullopt;
    const int row = id / columns, column = id % columns;
    row0 = std::min(row0, row);
    row1 = std::max(row1, row);
    column0 = std::min(column0, column);
    column1 = std::max(column1, column);
    const double s = options_.board.square_m;
    board.emplace_back(column * s, row * s, 0.0);
    v.points.push_back(
        {Vec3(column * s, row * s, 0.0), Vec2(seen[i].x, seen[i].y)});
  }
  if (row1 == row0 || column1 == column0) return std::nullopt;  // on a line

  std::vector<cv::Mat> rs, ts;
  cv::Mat errors;
  try {
    cv::solvePnPGeneric(board, seen, cv::Matx33d::eye(), cv::noArray(), rs, ts,
                        false, cv::SOLVEPNP_IPPE, cv::noArray(), cv::noArray(),
                        errors);
  } catch (const cv::Exception&) {
    return std::nullopt;
  }
  if (rs.empty()) return std::nullopt;
  Pose T = Pose::Identity();
  T.linear() = ExpSO3(Vec3(rs[0].at<double>(0), rs[0].at<double>(1),
                           rs[0].at<double>(2)));
  T.translation() =
      Vec3(ts[0].at<double>(0), ts[0].at<double>(1), ts[0].at<double>(2));
  v.T_board_camera = T.inverse();

  const double scale = Focal(camera) / kPixelSigma;
  double sum = 0.0;
  for (int i = 0; i < 10; ++i) {
    Mat6 H = Mat6::Zero();
    Vec6 b = Vec6::Zero();
    sum = 0.0;
    const Pose T_camera_board = v.T_board_camera.inverse();
    for (const Point& p : v.points) {
      const Vec3 c = T_camera_board * p.board;
      if (c.z() < 1e-3) return std::nullopt;
      const Vec2 r = scale * (Project(c) - p.seen);
      const double w = Huber(r.norm(), kHuber);
      const Mat2x6 J = scale * ProjectionJacobian(c) * PointJacobian(c);
      H += w * J.transpose() * J;
      b -= w * J.transpose() * r;
      sum += r.squaredNorm();
    }
    v.information = H;
    const Eigen::LDLT<Mat6> ldlt(H);
    const Vec6 d = ldlt.solve(b);
    if (!d.allFinite()) return std::nullopt;
    v.T_board_camera = v.T_board_camera * ExpSE3(d);
    if (d.norm() < 1e-9) break;
  }
  const double rms = std::sqrt(sum / v.points.size()) * kPixelSigma;
  if (rms > kMaxViewRms || !IsFinite(v.T_board_camera)) return std::nullopt;
  return v;
}

std::array<bool, 2> RigCalibrator::AddViews(int64_t stamp_ns,
                                            const BoardCorners& left,
                                            const BoardCorners& right) {
  if (!left_.empty() && stamp_ns <= left_.back().stamp_ns) {
    return {false, false};
  }
  auto l = MakeView(stamp_ns, options_.left, left);
  auto r = MakeView(stamp_ns, options_.right, right);
  if (l) {
    left_.push_back(*l);
    left_.back().points.clear();
  }
  if (l && r) {
    // Many views of one spot would only outweigh the others
    bool fresh = true;
    for (const StereoView& s : stereo_) {
      const Pose d = s.left.T_board_camera.inverse() * l->T_board_camera;
      if (d.translation().norm() < 0.05 && LogSO3(d.linear()).norm() < 0.1) {
        fresh = false;
        break;
      }
    }
    if (fresh && stereo_.size() < kMaxStereoViews) stereo_.push_back({*l, *r});
  }
  return {l.has_value(), r.has_value()};
}

void RigCalibrator::AddImu(const ImuSample& sample) {
  if (!sample.has_gyro || !sample.has_accel) return;
  if (!imu_.empty()) {
    const int64_t dt = sample.timestamp_ns - imu_.back().timestamp_ns;
    if (dt <= 0) return;
    if (dt <= kMaxImuGap_ns) turned_ += sample.gyro.cwiseAbs() * (dt * 1e-9);
  }
  imu_.push_back(sample);
}

std::optional<StereoExtrinsics> RigCalibrator::SolveStereo() const {
  const size_t n = stereo_.size();
  if (n < static_cast<size_t>(kMinStereoViews)) return std::nullopt;
  // Start from the view that agrees best with the others
  Pose E = Pose::Identity();
  double best = std::numeric_limits<double>::infinity();
  std::vector<Pose> each;
  for (const StereoView& s : stereo_) {
    each.push_back(s.left.T_board_camera.inverse() * s.right.T_board_camera);
  }
  for (const Pose& a : each) {
    std::vector<double> d;
    for (const Pose& b : each) {
      const Pose e = a.inverse() * b;
      d.push_back(e.translation().norm() + LogSO3(e.linear()).norm());
    }
    const double m = Median(d);
    if (m < best) {
      best = m;
      E = a;
    }
  }
  std::vector<Pose> T;  // the left camera on the board
  for (const StereoView& s : stereo_) T.push_back(s.left.T_board_camera);

  const double fl = Focal(options_.left) / kPixelSigma;
  const double fr = Focal(options_.right) / kPixelSigma;
  auto cost = [&](const std::vector<Pose>& poses, const Pose& e) {
    double c = 0.0;
    for (size_t i = 0; i < n; ++i) {
      const Pose l = poses[i].inverse(), r = (poses[i] * e).inverse();
      auto add = [&](const std::vector<Point>& points, const Pose& t,
                     double f) {
        for (const Point& p : points) {
          const Vec3 x = t * p.board;
          if (x.z() < 1e-3) c += 1e6;
          else c += Problem::Loss(f * (Project(x) - p.seen).norm(), kHuber);
        }
      };
      add(stereo_[i].left.points, l, fl);
      add(stereo_[i].right.points, r, fr);
    }
    return c;
  };
  Mat6 S = Mat6::Zero();
  double current = cost(T, E), lambda = 1e-6;
  for (int iteration = 0; iteration < 50; ++iteration) {
    std::vector<Mat6> H(n, Mat6::Zero()), C(n, Mat6::Zero());
    std::vector<Vec6> b(n, Vec6::Zero());
    Mat6 He = Mat6::Zero();
    Vec6 be = Vec6::Zero();
    const Mat3 Rt = E.linear().transpose();
    for (size_t i = 0; i < n; ++i) {
      const Pose l = T[i].inverse(), E_inv = E.inverse();
      for (const Point& p : stereo_[i].left.points) {
        const Vec3 x = l * p.board;
        const Vec2 r = fl * (Project(x) - p.seen);
        const double w = Huber(r.norm(), kHuber);
        const Mat2x6 J = fl * ProjectionJacobian(x) * PointJacobian(x);
        H[i] += w * J.transpose() * J;
        b[i] -= w * J.transpose() * r;
      }
      for (const Point& p : stereo_[i].right.points) {
        const Vec3 x = l * p.board, y = E_inv * x;
        const Vec2 r = fr * (Project(y) - p.seen);
        const double w = Huber(r.norm(), kHuber);
        const Mat2x3 P = fr * ProjectionJacobian(y);
        const Mat2x6 J = P * Rt * PointJacobian(x), K = P * PointJacobian(y);
        H[i] += w * J.transpose() * J;
        C[i] += w * J.transpose() * K;
        b[i] -= w * J.transpose() * r;
        He += w * K.transpose() * K;
        be -= w * K.transpose() * r;
      }
    }
    bool improved = false;
    double step = 0.0;
    for (int attempt = 0; attempt < 10 && !improved; ++attempt) {
      Mat6 s = He;
      s.diagonal() *= 1.0 + lambda;
      Vec6 r = be;
      std::vector<Eigen::LDLT<Mat6>> f(n);
      for (size_t i = 0; i < n; ++i) {
        Mat6 h = H[i];
        h.diagonal() *= 1.0 + lambda;
        f[i].compute(h);
        s -= C[i].transpose() * f[i].solve(C[i]);
        r -= C[i].transpose() * f[i].solve(b[i]);
      }
      const Vec6 de = s.ldlt().solve(r);
      std::vector<Pose> next = T;
      for (size_t i = 0; i < n; ++i) {
        next[i] = T[i] * ExpSE3(f[i].solve(b[i] - C[i] * de));
      }
      const Pose e = E * ExpSE3(de);
      const double c = cost(next, e);
      if (c <= current) {
        step = current - c;
        current = c;
        T = std::move(next);
        E = Rigid(e);
        S = s;
        lambda = std::max(1e-9, lambda * 0.1);
        improved = true;
      } else {
        lambda *= 10.0;
      }
    }
    if (!improved || step < 1e-9 * (1.0 + current)) break;
  }

  StereoExtrinsics out;
  double sum = 0.0, weighted = 0.0;
  size_t count = 0;
  for (size_t i = 0; i < n; ++i) {
    const Pose l = T[i].inverse(), r = (T[i] * E).inverse();
    double view = 0.0;
    auto add = [&](const std::vector<Point>& points, const Pose& t, double f) {
      for (const Point& p : points) {
        const double e = f * (Project(t * p.board) - p.seen).norm();
        view += e * e;
        weighted += Huber(e, kHuber) * e * e;
      }
    };
    add(stereo_[i].left.points, l, fl);
    add(stereo_[i].right.points, r, fr);
    const size_t m =
        stereo_[i].left.points.size() + stereo_[i].right.points.size();
    sum += view;
    count += m;
    if (std::sqrt(view / m) * kPixelSigma < kMaxViewRms) ++out.views;
  }
  out.rms_px = std::sqrt(sum / count) * kPixelSigma;
  if (out.views < kMinStereoViews || out.rms_px > kMaxViewRms || !IsFinite(E)) {
    return std::nullopt;
  }
  const double freedom = 2.0 * count - 6.0 * n - 6.0;
  const double floor = kPixelFloor / kPixelSigma;
  const Mat6 cov = S.ldlt().solve(Mat6::Identity()) *
                   std::max(weighted / freedom, floor * floor);
  out.T_left_right = E;
  const Mat3 R = E.linear();
  out.rotation_sigma =
      (R * cov.topLeftCorner<3, 3>() * R.transpose()).diagonal().cwiseSqrt();
  out.position_sigma = (R * cov.bottomRightCorner<3, 3>() * R.transpose())
                           .diagonal()
                           .cwiseSqrt();
  return out;
}

std::optional<ImuExtrinsics> RigCalibrator::SolveImu() const {
  // The views the readings cover, for any time offset
  std::vector<Measurement> views;
  if (imu_.size() < 2) return std::nullopt;
  const int64_t margin = std::llround(kMaxTimeOffset * 1e9);
  const size_t stride = 1 + left_.size() / kMaxImuSolveViews;
  for (size_t i = 0; i < left_.size(); i += stride) {
    const View& v = left_[i];
    if (v.stamp_ns - margin < imu_.front().timestamp_ns ||
        v.stamp_ns + margin > imu_.back().timestamp_ns) {
      continue;
    }
    const Eigen::LLT<Mat6> llt(v.information);
    if (llt.info() != Eigen::Success) continue;
    views.push_back({v.stamp_ns, v.T_board_camera, llt.matrixU()});
  }
  const size_t n = views.size();
  if (n < static_cast<size_t>(kMinImuViews)) return std::nullopt;

  Shared g;
  g.X = options_.T_imu_left;
  double td = 0.0;
  Mat3 R = g.X.linear();
  AlignRates(imu_, views, options_, &R, &g.bg, &td);
  g.X.linear() = R;

  Problem p{imu_, views, options_};
  p.Linearize(td, g);
  if (std::count_if(p.links.begin(), p.links.end(), [](const auto& l) {
        return l.valid;
      }) < kMinImuViews / 2) {
    return std::nullopt;
  }
  std::vector<State> s(n);
  Vec3 up = Vec3::Zero();
  for (size_t k = 0; k < n; ++k) {
    s[k].T = views[k].T_board_camera * g.X.inverse();
    up += s[k].T.linear() * p.readings[k].second;
  }
  if (up.norm() < 1e-6) return std::nullopt;
  g.g = -kGravity * up.normalized();
  for (size_t k = 0; k < n; ++k) {
    const size_t a = k > 0 && p.links[k - 1].valid ? k - 1 : k;
    const size_t b = k + 1 < n && p.links[k].valid ? k + 1 : k;
    if (a == b) continue;
    s[k].v = (s[b].T.translation() - s[a].T.translation()) /
             ((views[b].stamp_ns - views[a].stamp_ns) * 1e-9);
  }

  NormalEquations eq;
  double lambda = 1e-4;
  int settled = 0;
  for (int iteration = 0; iteration < 60 && settled < 2; ++iteration) {
    // Outliers are what stands out from the rest, whatever the noise is
    std::vector<double> e(n);
    for (size_t k = 0; k < n; ++k) {
      e[k] =
          (views[k].sqrt_information * p.VisionResidual(k, s[k], g)).norm();
    }
    p.huber = std::max(kHuber, 2.0 * Median(e));
    const double current = p.Cost(s, g);
    eq.Build(p, s, g);
    bool improved = false;
    double gain = 0.0;
    for (int attempt = 0; attempt < 10 && !improved; ++attempt) {
      std::vector<Vec9> ds;
      VecG dg;
      if (eq.Solve(lambda, &ds, &dg)) {
        std::vector<State> next(n);
        for (size_t k = 0; k < n; ++k) next[k] = s[k].Plus(ds[k]);
        const Shared shared = g.Plus(dg);
        const double c = p.Cost(next, shared);
        if (std::isfinite(c) && c <= current) {
          gain = (current - c) / (1.0 + current);
          s = std::move(next);
          g = shared;
          improved = true;
          lambda = std::max(1e-10, lambda * 0.1);
          continue;
        }
      }
      lambda *= 10.0;
    }
    if (!improved) break;
    settled = gain < 1e-7 ? settled + 1 : 0;
    // Move the states to the new image times, and integrate again
    const double shift = std::clamp(p.td0 + g.td, -kMaxTimeOffset,
                                    kMaxTimeOffset) -
                         p.td0;
    for (size_t k = 0; k < n; ++k) {
      const Vec3 a = s[k].T.linear() * (p.readings[k].second - g.ba) + g.g;
      Vec6 xi;
      xi << (p.readings[k].first - g.bg) * shift,
          s[k].T.linear().transpose() * s[k].v * shift;
      s[k].T = Rigid(s[k].T * ExpSE3(xi));
      s[k].v += a * shift;
    }
    g.X = Rigid(g.X);
    g.td = 0.0;
    p.Linearize(p.td0 + shift, g);
  }

  eq.Build(p, s, g);
  std::vector<Vec9> ds;
  VecG dg;
  MatG cov;
  if (!eq.Solve(0.0, &ds, &dg, &cov)) return std::nullopt;

  // The assumed noise may be too small, never too large: judged by the
  // residuals the many states leave over
  double chi2 = 0.0, freedom = 0.0, rotation = 0.0, position = 0.0;
  int used = 0;
  for (size_t k = 0; k < n; ++k) {
    const Vec6 r = p.VisionResidual(k, s[k], g);
    const double e = (views[k].sqrt_information * r).norm();
    chi2 += Huber(e, p.huber) * e * e;
    freedom += 6.0 - kS;
    if (e <= 2.0 * p.huber) {
      ++used;
      rotation += r.head<3>().squaredNorm();
      position += r.tail<3>().squaredNorm();
    }
    if (k + 1 < n && p.links[k].valid) {
      chi2 +=
          (p.links[k].sqrt_information * p.ImuResidual(k, s[k], s[k + 1], g))
              .squaredNorm();
      freedom += 9.0;
    }
  }
  if (used < kMinImuViews || freedom < 1.0) return std::nullopt;
  // The prior's sigma is as given, so only what the data say is scaled
  const double scale = std::max(1.0, chi2 / freedom);
  if (scale > 1.0) {
    const MatG J0 = Numeric<kG, kG>(
        [&](const VecG& d) { return p.PriorResidual(g.Plus(d)); });
    const MatG prior = J0.transpose() * J0;
    const MatG all = cov.ldlt().solve(MatG::Identity());
    const MatG scaled = (all - prior) / scale + prior;
    cov = MatG(0.5 * (scaled + scaled.transpose()))
              .ldlt()
              .solve(MatG::Identity());
  }

  ImuExtrinsics out;
  out.T_imu_left = g.X;
  const Mat3 Rx = g.X.linear();
  out.rotation_sigma =
      (Rx * cov.block<3, 3>(0, 0) * Rx.transpose()).diagonal().cwiseSqrt();
  out.position_sigma =
      (Rx * cov.block<3, 3>(3, 3) * Rx.transpose()).diagonal().cwiseSqrt();
  out.time_offset_s = p.td0;
  out.time_offset_sigma_s = std::sqrt(cov(kTd, kTd));
  out.gyro_bias = g.bg;
  out.accel_bias = g.ba;
  out.rms_rotation = std::sqrt(rotation / used);
  out.rms_position = std::sqrt(position / used);
  out.views = used;
  if (!IsFinite(g.X) || !cov.allFinite()) return std::nullopt;
  return out;
}

}  // namespace vio
