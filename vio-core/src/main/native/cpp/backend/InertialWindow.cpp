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

#include "vio/backend/InertialWindow.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/LU>

namespace vio {

namespace {
using Mat9 = Eigen::Matrix<double, 9, 9>;
using Vec9 = Eigen::Matrix<double, 9, 1>;
constexpr int TH = 0, P = 3, V = 6, BG = 9, BA = 12;
const Vec3 kGravityWorld(0.0, 0.0, -kGravity);

Mat3 RightJacobian(const Vec3& w) { return LeftJacobianSO3(-w); }

// Cost of a robust residual with squared norm s, and the weight of its
// squares
double Huber(double s, double k, double* weight) {
  if (s <= k * k) {
    *weight = 1.0;
    return s;
  }
  const double n = std::sqrt(s);
  *weight = k / n;
  return 2.0 * k * n - k * k;
}
}  // namespace

void Preintegration::Integrate(const Vec3& gyro_bias, const Vec3& accel_bias,
                               const Noise& noise) {
  bg = gyro_bias;
  ba = accel_bias;
  dt = 0.0;
  R.setIdentity();
  v.setZero();
  p.setZero();
  R_bg.setZero();
  v_bg.setZero();
  v_ba.setZero();
  p_bg.setZero();
  p_ba.setZero();
  covariance.setZero();
  for (const Step& s : steps) {
    const double h = s.dt;
    const Vec3 w = s.gyro - bg, a = s.accel - ba;
    const Mat3 dR = ExpSO3(w * h);
    const Mat3 Ra = R * Hat(a);
    Mat9 A = Mat9::Identity();
    A.block<3, 3>(0, 0) = dR.transpose();
    A.block<3, 3>(3, 0) = -Ra * h;
    A.block<3, 3>(6, 0) = -0.5 * Ra * h * h;
    A.block<3, 3>(6, 3) = Mat3::Identity() * h;
    const Mat3 rate =
        noise.gyro * noise.gyro * Mat3::Identity() +
        noise.scale_correlation_s *
            (noise.gyro_scale * noise.gyro_scale *
                 w.cwiseProduct(w).asDiagonal().toDenseMatrix() +
             noise.gyro_misalignment * noise.gyro_misalignment *
                 (w.squaredNorm() * Mat3::Identity() - w * w.transpose()));
    covariance = A * covariance * A.transpose();
    covariance.block<3, 3>(0, 0) += rate * h;
    const double q = noise.accel * noise.accel * h;
    covariance.block<3, 3>(3, 3) += q * Mat3::Identity();
    covariance.block<3, 3>(6, 6) += 0.25 * q * h * h * Mat3::Identity();
    covariance.block<3, 3>(6, 3) += 0.5 * q * h * Mat3::Identity();
    covariance.block<3, 3>(3, 6) += 0.5 * q * h * Mat3::Identity();
    // In this order: each uses the others' values from before the step
    p_bg += v_bg * h - 0.5 * Ra * R_bg * h * h;
    p_ba += v_ba * h - 0.5 * R * h * h;
    v_bg -= Ra * R_bg * h;
    v_ba -= R * h;
    R_bg = dR.transpose() * R_bg - RightJacobian(w * h) * h;
    p += v * h + 0.5 * (R * a) * h * h;
    v += R * a * h;
    R = R * dR;
    dt += h;
  }
  R = ClosestRotation(R);
}

bool InertialWindow::Options::Set(const std::string& name, double value) {
  if (name == "frames") return frames = static_cast<int>(value), true;
  if (name == "iterations") return iterations = static_cast<int>(value), true;
  if (name == "min_points") return min_points = static_cast<int>(value), true;
  if (name == "consume_tracked") return consume_tracked = value != 0.0, true;
  const std::pair<const char*, double*> numbers[] = {
      {"period_s", &period_s},
      {"after_tags_s", &after_tags_s},
      {"max_turn_error_dps", &max_turn_error_dps},
      {"max_speed_error", &max_speed_error},
      {"pixel_sigma", &pixel_sigma},
      {"disparity_sigma", &disparity_sigma},
      {"huber", &huber},
      {"outlier", &outlier},
      {"keyframe_px", &keyframe_px},
      {"keyframe_shared", &keyframe_shared},
      {"keyframe_s", &keyframe_s},
  };
  for (const auto& [key, field] : numbers) {
    if (name == key) return *field = value, true;
  }
  return false;
}

InertialWindow::InertialWindow(const StereoCamera& camera,
                               const Pose& T_body_cam, const Options& options,
                               const Preintegration::Noise& noise,
                               double gyro_bias_walk, double accel_bias_walk)
    : camera_(camera),
      T_body_cam_(T_body_cam),
      T_cam_body_(T_body_cam.inverse()),
      options_(options),
      noise_(noise),
      gyro_bias_walk_(gyro_bias_walk),
      accel_bias_walk_(accel_bias_walk) {}

void InertialWindow::Start(const State& state, const StartSigma& sigma,
                           const std::vector<Sighting>& sightings) {
  views_.clear();
  points_.clear();
  View view;
  view.id = next_id_++;
  view.state = state;
  views_.push_back(view);
  for (const Sighting& s : sightings) {
    points_[s.id].seen.push_back({view.id, s.u, s.v, s.d});
  }
  const auto w = [](double s) { return 1.0 / (s * s); };
  prior_.H = Eigen::MatrixXd::Zero(kDim, kDim);
  prior_.b = Eigen::VectorXd::Zero(kDim);
  prior_.ids = {view.id};
  prior_.at = {state};
  const Mat3 tilt =
      Vec3(w(sigma.tilt), w(sigma.tilt), w(1e-3)).asDiagonal().toDenseMatrix();
  prior_.H.block<3, 3>(TH, TH) = state.R.transpose() * tilt * state.R;
  prior_.H.block<3, 3>(P, P) = Mat3::Identity() * w(1e-3);
  prior_.H.block<3, 3>(V, V) = Mat3::Identity() * w(sigma.speed);
  prior_.H.block<3, 3>(BG, BG) = Mat3::Identity() * w(sigma.gyro_bias);
  prior_.H.block<3, 3>(BA, BA) = Mat3::Identity() * w(sigma.accel_bias);
  last_.linear() = state.R;
  last_.translation() = state.p;
}

int InertialWindow::IndexOf(int64_t view) const {
  for (size_t i = 0; i < views_.size(); ++i) {
    if (views_[i].id == view) return static_cast<int>(i);
  }
  return -1;
}

Eigen::Matrix<double, InertialWindow::kDim, 1> InertialWindow::Difference(
    const State& at, const State& x) {
  Eigen::Matrix<double, kDim, 1> d;
  d << LogSO3(at.R.transpose() * x.R), x.p - at.p, x.v - at.v, x.bg - at.bg,
      x.ba - at.ba;
  return d;
}

void InertialWindow::Move(State* x, const Eigen::Matrix<double, kDim, 1>& dx) {
  x->R = ClosestRotation(x->R * ExpSO3(dx.segment<3>(TH)));
  x->p += dx.segment<3>(P);
  x->v += dx.segment<3>(V);
  x->bg += dx.segment<3>(BG);
  x->ba += dx.segment<3>(BA);
}

bool InertialWindow::Residual(const State& x, const Observation& o,
                              const Vec3& world, Vec3* r,
                              Eigen::Matrix<double, 3, 6>* J_view,
                              Mat3* J_point) const {
  const Vec3 body = x.R.transpose() * (world - x.p);
  const Vec3 q = T_cam_body_ * body;
  if (q.z() < 0.05) return false;
  const double iz = 1.0 / q.z(), fb = camera_.fx * camera_.baseline;
  const double su = 1.0 / options_.pixel_sigma;
  const bool stereo = !std::isnan(o.d);
  const double sd = stereo ? 1.0 / options_.disparity_sigma : 0.0;
  *r << su * (camera_.fx * q.x() * iz + camera_.cx - o.u),
      su * (camera_.fy * q.y() * iz + camera_.cy - o.v),
      stereo ? sd * (fb * iz + disparity_.At(camera_, o.u) - o.d) : 0.0;
  if (!J_view) return true;
  Mat3 J;
  J << su * camera_.fx * iz, 0, -su * camera_.fx * q.x() * iz * iz, 0,
      su * camera_.fy * iz, -su * camera_.fy * q.y() * iz * iz, 0, 0,
      -sd * fb * iz * iz;
  const Mat3 Jb = J * T_cam_body_.linear();
  J_view->leftCols<3>() = Jb * Hat(body);
  *J_point = Jb * x.R.transpose();
  J_view->rightCols<3>() = -*J_point;
  return true;
}

void InertialWindow::AddImuFactor(int j, Eigen::MatrixXd* H, Eigen::VectorXd* b,
                                  double* cost) const {
  const State &x = views_[j - 1].state, &y = views_[j].state;
  const Preintegration& m = views_[j].imu;
  const Vec3 dbg = x.bg - m.bg, dba = x.ba - m.ba;
  const Mat3 Rt = x.R.transpose();
  const Vec3 dv = Rt * (y.v - x.v - kGravityWorld * m.dt);
  const Vec3 dp =
      Rt * (y.p - x.p - x.v * m.dt - 0.5 * kGravityWorld * m.dt * m.dt);
  Vec9 r;
  r.head<3>() = LogSO3((m.R * ExpSO3(m.R_bg * dbg)).transpose() * Rt * y.R);
  r.segment<3>(3) = dv - (m.v + m.v_bg * dbg + m.v_ba * dba);
  r.tail<3>() = dp - (m.p + m.p_bg * dbg + m.p_ba * dba);
  Mat9 C = m.covariance;
  C.diagonal().array() += 1e-12;
  const Mat9 W = C.ldlt().solve(Mat9::Identity());
  const Vec3 rg = y.bg - x.bg, ra = y.ba - x.ba;
  const double wg = 1.0 / (gyro_bias_walk_ * gyro_bias_walk_ * m.dt);
  const double wa = 1.0 / (accel_bias_walk_ * accel_bias_walk_ * m.dt);
  *cost += r.dot(W * r) + wg * rg.squaredNorm() + wa * ra.squaredNorm();
  if (!H) return;
  Eigen::Matrix<double, 9, 2 * kDim> J =
      Eigen::Matrix<double, 9, 2 * kDim>::Zero();
  const Vec3 rr = r.head<3>();
  const Mat3 Jinv = RightJacobian(rr).inverse();
  J.block<3, 3>(0, TH) = -Jinv * y.R.transpose() * x.R;
  J.block<3, 3>(0, BG) =
      -Jinv * ExpSO3(rr).transpose() * RightJacobian(m.R_bg * dbg) * m.R_bg;
  J.block<3, 3>(0, kDim + TH) = Jinv;
  J.block<3, 3>(3, TH) = Hat(dv);
  J.block<3, 3>(3, V) = -Rt;
  J.block<3, 3>(3, BG) = -m.v_bg;
  J.block<3, 3>(3, BA) = -m.v_ba;
  J.block<3, 3>(3, kDim + V) = Rt;
  J.block<3, 3>(6, TH) = Hat(dp);
  J.block<3, 3>(6, P) = -Rt;
  J.block<3, 3>(6, V) = -Rt * m.dt;
  J.block<3, 3>(6, BG) = -m.p_bg;
  J.block<3, 3>(6, BA) = -m.p_ba;
  J.block<3, 3>(6, kDim + P) = Rt;
  const int at = (j - 1) * kDim;
  const Eigen::Matrix<double, 2 * kDim, 9> JtW = J.transpose() * W;
  H->block<2 * kDim, 2 * kDim>(at, at) += JtW * J;
  b->segment<2 * kDim>(at) += JtW * r;
  for (const auto& [k, w, e] :
       {std::tuple{BG, wg, rg}, std::tuple{BA, wa, ra}}) {
    H->block<3, 3>(at + k, at + k).diagonal().array() += w;
    H->block<3, 3>(at + kDim + k, at + kDim + k).diagonal().array() += w;
    H->block<3, 3>(at + k, at + kDim + k).diagonal().array() -= w;
    H->block<3, 3>(at + kDim + k, at + k).diagonal().array() -= w;
    b->segment<3>(at + k) -= w * e;
    b->segment<3>(at + kDim + k) += w * e;
  }
}

void InertialWindow::AddPrior(Eigen::MatrixXd* H, Eigen::VectorXd* b,
                              double* cost) const {
  const size_t n = prior_.ids.size();
  Eigen::VectorXd d(n * kDim);
  std::vector<int> at(n);
  for (size_t i = 0; i < n; ++i) {
    const int k = IndexOf(prior_.ids[i]);
    at[i] = k * kDim;
    d.segment<kDim>(i * kDim) = Difference(prior_.at[i], views_[k].state);
  }
  const Eigen::VectorXd Hd = prior_.H * d;
  *cost += d.dot(Hd) + 2.0 * prior_.b.dot(d);
  if (!H) return;
  for (size_t i = 0; i < n; ++i) {
    b->segment<kDim>(at[i]) +=
        prior_.b.segment<kDim>(i * kDim) + Hd.segment<kDim>(i * kDim);
    for (size_t j = 0; j < n; ++j) {
      H->block<kDim, kDim>(at[i], at[j]) +=
          prior_.H.block<kDim, kDim>(i * kDim, j * kDim);
    }
  }
}

double InertialWindow::Cost() const {
  double cost = 0.0;
  AddPrior(nullptr, nullptr, &cost);
  for (size_t j = 1; j < views_.size(); ++j) {
    AddImuFactor(static_cast<int>(j), nullptr, nullptr, &cost);
  }
  for (const auto& [id, p] : points_) {
    if (!p.placed) continue;
    for (const Observation& o : p.seen) {
      Vec3 r;
      double w;
      // Behind the camera: as bad as a sighting can be
      cost += Residual(views_[IndexOf(o.view)].state, o, p.world, &r, nullptr,
                       nullptr)
                  ? Huber(r.squaredNorm(), options_.huber, &w)
                  : 1e4;
    }
  }
  return cost;
}

void InertialWindow::Place() {
  const double fb = camera_.fx * camera_.baseline;
  for (auto& [id, p] : points_) {
    if (p.placed || p.seen.size() < 2) continue;
    for (const Observation& o : p.seen) {
      const double d = o.d - disparity_.At(camera_, o.u);
      if (std::isnan(d) || d < 0.5) continue;
      const double z = fb / d;
      const Vec3 q((o.u - camera_.cx) * z / camera_.fx,
                   (o.v - camera_.cy) * z / camera_.fy, z);
      const State& x = views_[IndexOf(o.view)].state;
      p.world = x.R * (T_body_cam_ * q) + x.p;
      p.placed = true;
      break;
    }
  }
}

bool InertialWindow::Optimize() {
  const int n = static_cast<int>(views_.size()) * kDim;
  double lambda = 1e-5;
  double cost = Cost();
  struct Eliminated {
    Point* point;
    std::vector<int> at;
    std::vector<Eigen::Matrix<double, 6, 3>> cross;
    Mat3 inverse;
    Vec3 gradient;
  };
  for (int round = 0; round < options_.iterations; ++round) {
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, n);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(n);
    double ignored = 0.0;
    AddPrior(&H, &b, &ignored);
    for (size_t j = 1; j < views_.size(); ++j) {
      AddImuFactor(static_cast<int>(j), &H, &b, &ignored);
    }
    std::vector<Eliminated> eliminated;
    eliminated.reserve(points_.size());
    for (auto& [id, p] : points_) {
      if (!p.placed) continue;
      Eliminated e;
      e.point = &p;
      e.gradient.setZero();
      Mat3 Hpp = Mat3::Zero();
      for (const Observation& o : p.seen) {
        const int at = IndexOf(o.view) * kDim;
        Vec3 r;
        Eigen::Matrix<double, 3, 6> J;
        Mat3 Jp;
        if (!Residual(views_[at / kDim].state, o, p.world, &r, &J, &Jp)) {
          continue;
        }
        double w;
        Huber(r.squaredNorm(), options_.huber, &w);
        H.block<6, 6>(at, at) += w * J.transpose() * J;
        b.segment<6>(at) += w * J.transpose() * r;
        Hpp += w * Jp.transpose() * Jp;
        e.gradient += w * Jp.transpose() * r;
        e.at.push_back(at);
        e.cross.push_back(w * J.transpose() * Jp);
      }
      Hpp.diagonal() *= 1.0 + lambda;
      Hpp.diagonal().array() += 1e-6;  // a far point's depth
      e.inverse = Hpp.inverse();
      for (size_t i = 0; i < e.at.size(); ++i) {
        const Eigen::Matrix<double, 6, 3> K = e.cross[i] * e.inverse;
        b.segment<6>(e.at[i]) -= K * e.gradient;
        for (size_t j = 0; j < e.at.size(); ++j) {
          H.block<6, 6>(e.at[i], e.at[j]).noalias() -=
              K * e.cross[j].transpose();
        }
      }
      eliminated.push_back(std::move(e));
    }
    Eigen::MatrixXd A = H;
    A.diagonal() *= 1.0 + lambda;
    const Eigen::VectorXd dx = A.ldlt().solve(-b);
    if (!dx.allFinite()) return false;
    std::vector<State> before;
    std::vector<Vec3> points_before;
    for (size_t i = 0; i < views_.size(); ++i) {
      before.push_back(views_[i].state);
      Move(&views_[i].state, dx.segment<kDim>(i * kDim));
    }
    for (const Eliminated& e : eliminated) {
      points_before.push_back(e.point->world);
      Vec3 g = e.gradient;
      for (size_t i = 0; i < e.at.size(); ++i) {
        g += e.cross[i].transpose() * dx.segment<6>(e.at[i]);
      }
      e.point->world -= e.inverse * g;
    }
    const double now = Cost();
    if (!(now <= cost)) {
      for (size_t i = 0; i < views_.size(); ++i) views_[i].state = before[i];
      for (size_t i = 0; i < eliminated.size(); ++i) {
        eliminated[i].point->world = points_before[i];
      }
      lambda = std::fmax(lambda * 100.0, 1e-3);
      continue;
    }
    const bool done = cost - now < 1e-4 * std::abs(cost);
    cost = now;
    lambda = std::fmax(lambda * 0.1, 1e-8);
    if (done) break;
  }
  return true;
}

void InertialWindow::DropOutliers() {
  const double limit = options_.outlier * options_.outlier;
  for (auto it = points_.begin(); it != points_.end();) {
    Point& p = it->second;
    if (p.placed) {
      std::erase_if(p.seen, [&](const Observation& o) {
        Vec3 r;
        return !Residual(views_[IndexOf(o.view)].state, o, p.world, &r, nullptr,
                         nullptr) ||
               r.squaredNorm() > limit;
      });
      const bool depth =
          std::any_of(p.seen.begin(), p.seen.end(),
                      [](const Observation& o) { return !std::isnan(o.d); });
      if (p.seen.size() < 2 || !depth) p.placed = false;
    }
    it = p.seen.empty() ? points_.erase(it) : std::next(it);
  }
}

bool InertialWindow::LastWasKeyframe() const {
  // Is the view before the newest far enough from the one before it?
  const size_t n = views_.size();
  if (n < 3) return true;
  const View &a = views_[n - 3], &b = views_[n - 2];
  if (b.imu.dt >= options_.keyframe_s) return true;
  // The turn between them, in the camera
  const Mat3 R = T_cam_body_.linear() * b.state.R.transpose() * a.state.R *
                 T_body_cam_.linear();
  int seen = 0;
  std::vector<double> moved;
  for (const auto& [id, p] : points_) {
    const Observation *in_a = nullptr, *in_b = nullptr;
    for (const Observation& o : p.seen) {
      if (o.view == a.id) in_a = &o;
      if (o.view == b.id) in_b = &o;
    }
    if (!in_a) continue;
    ++seen;
    if (!in_b) continue;
    const Vec3 q = R * Vec3((in_a->u - camera_.cx) / camera_.fx,
                            (in_a->v - camera_.cy) / camera_.fy, 1.0);
    if (q.z() < 0.1) continue;
    moved.push_back(
        std::hypot(camera_.fx * q.x() / q.z() + camera_.cx - in_b->u,
                   camera_.fy * q.y() / q.z() + camera_.cy - in_b->v));
  }
  if (moved.size() < options_.keyframe_shared * seen || moved.empty()) {
    return true;
  }
  std::nth_element(moved.begin(), moved.begin() + moved.size() / 2,
                   moved.end());
  return moved[moved.size() / 2] >= options_.keyframe_px;
}

void InertialWindow::Eliminate(Eigen::MatrixXd* H, Eigen::VectorXd* b, int at,
                               int n) {
  const int total = static_cast<int>(H->rows()), rest = total - n;
  std::vector<int> keep;
  keep.reserve(rest);
  for (int i = 0; i < total; ++i) {
    if (i < at || i >= at + n) keep.push_back(i);
  }
  const Eigen::MatrixXd Hmm = H->block(at, at, n, n);
  const Eigen::VectorXd bm = b->segment(at, n);
  const Eigen::MatrixXd Hrm = (*H)(keep, Eigen::seqN(at, n));
  const Eigen::MatrixXd Hrr = (*H)(keep, keep);
  const Eigen::VectorXd br = (*b)(keep);
  // Directions nothing is known about say nothing about the rest either
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(
      0.5 * (Hmm + Hmm.transpose()));
  const Eigen::VectorXd inverse = eigen.eigenvalues().unaryExpr(
      [](double v) { return v > 1e-8 ? 1.0 / v : 0.0; });
  const Eigen::MatrixXd K = Hrm * eigen.eigenvectors() * inverse.asDiagonal() *
                            eigen.eigenvectors().transpose();
  const Eigen::MatrixXd left = Hrr - K * Hrm.transpose();
  *H = 0.5 * (left + left.transpose());
  *b = br - K * bm;
}

void InertialWindow::RemoveLast() {
  const int k = static_cast<int>(views_.size()) - 2;
  const int64_t id = views_[k].id;
  for (size_t i = 0; i < prior_.ids.size(); ++i) {
    if (prior_.ids[i] != id) continue;
    Eliminate(&prior_.H, &prior_.b, static_cast<int>(i) * kDim, kDim);
    prior_.ids.erase(prior_.ids.begin() + i);
    prior_.at.erase(prior_.at.begin() + i);
    break;
  }
  for (auto it = points_.begin(); it != points_.end();) {
    std::erase_if(it->second.seen,
                  [id](const Observation& o) { return o.view == id; });
    if (it->second.seen.size() < 2) it->second.placed = false;
    it = it->second.seen.empty() ? points_.erase(it) : std::next(it);
  }
  Preintegration joined = views_[k].imu;
  const Preintegration& after = views_[k + 1].imu;
  joined.steps.insert(joined.steps.end(), after.steps.begin(),
                      after.steps.end());
  joined.Integrate(views_[k - 1].state.bg, views_[k - 1].state.ba, noise_);
  views_[k + 1].imu = std::move(joined);
  views_.erase(views_.begin() + k);
}

void InertialWindow::RemoveOldest() {
  const int n = static_cast<int>(views_.size()) * kDim;
  const int64_t id = views_.front().id, newest = views_.back().id;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, n);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(n);
  double ignored = 0.0;
  AddPrior(&H, &b, &ignored);
  if (views_.size() > 1) AddImuFactor(1, &H, &b, &ignored);
  for (auto it = points_.begin(); it != points_.end();) {
    Point& p = it->second;
    const bool here = p.seen.front().view == id;
    const bool tracked = p.seen.back().view == newest;
    if (!here) {
      ++it;
      continue;
    }
    if (p.placed && (!tracked || options_.consume_tracked)) {
      Mat3 Hpp = Mat3::Identity() * 1e-6;
      Vec3 bp = Vec3::Zero();
      std::vector<std::pair<int, Eigen::Matrix<double, 6, 3>>> cross;
      for (const Observation& o : p.seen) {
        const int at = IndexOf(o.view) * kDim;
        Vec3 r;
        Eigen::Matrix<double, 3, 6> J;
        Mat3 Jp;
        if (!Residual(views_[at / kDim].state, o, p.world, &r, &J, &Jp)) {
          continue;
        }
        double w;
        Huber(r.squaredNorm(), options_.huber, &w);
        H.block<6, 6>(at, at) += w * J.transpose() * J;
        b.segment<6>(at) += w * J.transpose() * r;
        Hpp += w * Jp.transpose() * Jp;
        bp += w * Jp.transpose() * r;
        cross.emplace_back(at, w * J.transpose() * Jp);
      }
      const Mat3 inverse = Hpp.inverse();
      for (const auto& [i, Ci] : cross) {
        const Eigen::Matrix<double, 6, 3> K = Ci * inverse;
        b.segment<6>(i) -= K * bp;
        for (const auto& [j, Cj] : cross) {
          H.block<6, 6>(i, j) -= K * Cj.transpose();
        }
      }
      it = points_.erase(it);
      continue;
    }
    p.seen.erase(p.seen.begin());
    if (p.seen.size() < 2) p.placed = false;
    it = p.seen.empty() ? points_.erase(it) : std::next(it);
  }
  Eliminate(&H, &b, 0, kDim);
  views_.erase(views_.begin());
  // Keep only the views it says something about
  prior_.ids.clear();
  prior_.at.clear();
  std::vector<int> keep;
  for (size_t i = 0; i < views_.size(); ++i) {
    const int at = static_cast<int>(i) * kDim;
    if (H.block(at, 0, kDim, H.cols()).cwiseAbs().maxCoeff() < 1e-12) continue;
    prior_.ids.push_back(views_[i].id);
    prior_.at.push_back(views_[i].state);
    for (int k = 0; k < kDim; ++k) keep.push_back(at + k);
  }
  prior_.H = Eigen::MatrixXd(H(keep, keep));
  prior_.b = Eigen::VectorXd(b(keep));
}

std::optional<InertialWindow::Motion> InertialWindow::Add(
    const std::vector<Preintegration::Step>& steps,
    const std::vector<Sighting>& sightings, const DisparityError& disparity) {
  if (!running() || steps.empty()) {
    Stop();
    return std::nullopt;
  }
  disparity_ = disparity;
  View view;
  view.id = next_id_++;
  const State& x = views_.back().state;
  view.imu.steps = steps;
  view.imu.Integrate(x.bg, x.ba, noise_);
  const Preintegration& m = view.imu;
  view.state = x;
  view.state.R = ClosestRotation(x.R * m.R);
  view.state.p =
      x.p + x.v * m.dt + 0.5 * kGravityWorld * m.dt * m.dt + x.R * m.p;
  view.state.v = x.v + kGravityWorld * m.dt + x.R * m.v;
  views_.push_back(std::move(view));
  for (const Sighting& s : sightings) {
    points_[s.id].seen.push_back({views_.back().id, s.u, s.v, s.d});
  }
  Place();
  // The biases moved too far for the first-order correction
  for (size_t j = 1; j < views_.size(); ++j) {
    const State& before = views_[j - 1].state;
    Preintegration& imu = views_[j].imu;
    if ((before.bg - imu.bg).norm() > 0.01 ||
        (before.ba - imu.ba).norm() > 0.1) {
      imu.Integrate(before.bg, before.ba, noise_);
    }
  }
  if (!Optimize()) {
    Stop();
    return std::nullopt;
  }
  DropOutliers();

  Motion out;
  const int64_t newest = views_.back().id;
  for (const auto& [id, p] : points_) {
    if (p.placed && p.seen.back().view == newest) ++out.points;
  }
  Pose now = Pose::Identity();
  now.linear() = views_.back().state.R;
  now.translation() = views_.back().state.p;
  out.T_prev_curr = Rigid(last_.inverse() * now);
  last_ = now;
  if (!IsFinite(now)) {
    Stop();
    return std::nullopt;
  }

  if (!LastWasKeyframe()) {
    RemoveLast();
  } else if (static_cast<int>(views_.size()) > options_.frames) {
    RemoveOldest();
  }
  return out;
}

}  // namespace vio
