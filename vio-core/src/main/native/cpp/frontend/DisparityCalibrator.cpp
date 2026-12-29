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

#include "vio/frontend/DisparityCalibrator.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

#include <Eigen/Cholesky>

namespace vio {

DisparityCalibrator::DisparityCalibrator(const StereoCamera& camera,
                                         const Options& options)
    : camera_(camera), options_(options), error_(options.prior) {}

Eigen::Matrix2d DisparityCalibrator::Options::PriorInformation() const {
  return prior_sigma.cwiseAbs2().cwiseInverse().asDiagonal();
}

Eigen::Vector2d DisparityCalibrator::sigma() const {
  return (information_ + options_.PriorInformation())
      .inverse()
      .diagonal()
      .cwiseSqrt();
}

bool DisparityCalibrator::Solve(const StereoCamera& camera,
                                const Options& options,
                                const std::vector<Sighting>& a,
                                const std::vector<Sighting>& b, Pose T_ba,
                                const Eigen::Vector2d& start,
                                Eigen::Vector2d* weighted,
                                Eigen::Matrix2d* information) {
  using Vec8 = Eigen::Matrix<double, 8, 1>;
  using Mat8 = Eigen::Matrix<double, 8, 8>;
  const double fb = camera.fx * camera.baseline;
  Eigen::Vector2d c = start;
  const size_t n = a.size();
  std::vector<Vec3> points(n);
  std::vector<Eigen::Vector2d> shape_a(n), shape_b(n);
  for (size_t i = 0; i < n; ++i) {
    shape_a[i] = DisparityError::Shape(camera, a[i].u);
    shape_b[i] = DisparityError::Shape(camera, b[i].u);
    const double z = fb / std::fmax(a[i].d - shape_a[i].dot(c), 0.5);
    points[i] = Vec3((a[i].u - camera.cx) * z / camera.fx,
                     (a[i].v - camera.cy) * z / camera.fy, z);
  }
  // Of a point in a camera: (u, v, disparity) and how they change with it
  const auto project = [&](const Vec3& p, const Eigen::Vector2d& shape, Vec3* e,
                           Mat3* J) {
    const double iz = 1.0 / p.z();
    *e = Vec3(camera.fx * p.x() * iz + camera.cx,
              camera.fy * p.y() * iz + camera.cy, fb * iz + shape.dot(c));
    *J << camera.fx * iz, 0, -camera.fx * p.x() * iz * iz, 0, camera.fy * iz,
        -camera.fy * p.y() * iz * iz, 0, 0, -fb * iz * iz;
  };
  Mat8 H;
  const Eigen::Matrix2d prior = options.PriorInformation();
  double last_step = 0.0;
  for (int round = 0; round < 8; ++round) {
    H.setZero();
    Vec8 g = Vec8::Zero();
    struct Point {
      Mat3 inverse;
      Vec3 gradient;
      Eigen::Matrix<double, 8, 3> cross;
      bool used = false;
    };
    std::vector<Point> eliminated(n);
    int used = 0;
    for (size_t i = 0; i < n; ++i) {
      const Vec3 q = T_ba * points[i];
      if (points[i].z() < 0.1 || q.z() < 0.1) continue;
      Vec3 ea, eb;
      Mat3 Ja, Jb;
      project(points[i], shape_a[i], &ea, &Ja);
      project(q, shape_b[i], &eb, &Jb);
      const Vec3 ra = Vec3(a[i].u, a[i].v, a[i].d) - ea;
      const Vec3 rb = Vec3(b[i].u, b[i].v, b[i].d) - eb;
      const double s2 = options.pixel_sigma * options.pixel_sigma;
      // Cauchy on the whole point: a slipped track is wrong in both views
      const double w =
          1.0 / (s2 * (1.0 + (ra.squaredNorm() + rb.squaredNorm()) / s2 / 6));
      // The motion as T_ba Exp-perturbed on the left: q + dt + dr x q
      Eigen::Matrix<double, 3, 8> Jm = Eigen::Matrix<double, 3, 8>::Zero();
      Jm.leftCols<3>() = -Jb * Hat(q);
      Jm.middleCols<3>(3) = Jb;
      Jm.block<1, 2>(2, 6) = shape_b[i].transpose();
      const Mat3 Jp = Jb * T_ba.linear();
      const Mat3 Hpp = w * (Ja.transpose() * Ja + Jp.transpose() * Jp);
      Point& e = eliminated[i];
      e.cross = w * Jm.transpose() * Jp;
      e.cross.bottomRows<2>() += w * shape_a[i] * Ja.row(2);
      e.gradient = w * (Ja.transpose() * ra + Jp.transpose() * rb);
      e.inverse = Hpp.inverse();
      e.used = e.inverse.allFinite();
      if (!e.used) continue;
      ++used;
      H += w * Jm.transpose() * Jm;
      H.bottomRightCorner<2, 2>() += w * shape_a[i] * shape_a[i].transpose();
      g += w * Jm.transpose() * rb;
      g.tail<2>() += w * ra.z() * shape_a[i];
      const Eigen::Matrix<double, 8, 3> K = e.cross * e.inverse;
      H -= K * e.cross.transpose();
      g -= K * e.gradient;
    }
    if (used < options.min_tracks) return false;
    Mat8 A = H;
    A.bottomRightCorner<2, 2>() += prior;
    g.tail<2>() -= prior * (c - options.prior);
    const Vec8 dx = A.ldlt().solve(g);
    if (!dx.allFinite()) return false;
    for (size_t i = 0; i < n; ++i) {
      const Point& e = eliminated[i];
      if (e.used) {
        points[i] += e.inverse * (e.gradient - e.cross.transpose() * dx);
      }
    }
    Pose step = Pose::Identity();
    step.linear() = ExpSO3(dx.head<3>());
    step.translation() = dx.segment<3>(3);
    T_ba = Rigid(step * T_ba);
    c += dx.tail<2>();
    last_step = dx.tail<2>().cwiseAbs().maxCoeff();
    if (dx.norm() < 1e-5) break;
  }
  if (last_step > 0.02) return false;
  const Eigen::Matrix2d info =
      H.bottomRightCorner<2, 2>() -
      H.block<2, 6>(6, 0) *
          H.topLeftCorner<6, 6>().ldlt().solve(H.block<6, 2>(0, 6));
  if (!info.allFinite() || !(info(0, 0) > 0.0) || !(info.determinant() > 0.0)) {
    return false;
  }
  // What this pair says by itself: without the prior that steadied it
  *weighted = (info + prior) * c - prior * options.prior;
  *information = info;
  return true;
}

void DisparityCalibrator::Update(const Features& features,
                                 const std::vector<float>& right_u,
                                 const Pose& T_world_cam, bool broken) {
  std::vector<Sighting> a, b;
  std::unordered_map<int, Sighting> now;
  now.reserve(features.size());
  for (size_t i = 0; i < features.size(); ++i) {
    if (std::isnan(right_u[i])) continue;
    const Sighting s{features.points[i].x, features.points[i].y,
                     features.points[i].x - right_u[i]};
    now.emplace(features.ids[i], s);
    const auto found = reference_.find(features.ids[i]);
    if (found != reference_.end()) {
      a.push_back(found->second);
      b.push_back(s);
    }
  }
  if (!broken && !reference_.empty()) {
    const Pose T_ba = T_world_cam.inverse() * T_world_ref_;
    if (T_ba.translation().norm() < options_.min_motion_m &&
        a.size() > options_.min_shared * reference_.size()) {
      return;
    }
    Eigen::Vector2d weighted;
    Eigen::Matrix2d information;
    if (static_cast<int>(a.size()) >= options_.min_tracks &&
        Solve(camera_, options_, a, b, T_ba, error_, &weighted, &information)) {
      const double k = 1.0 / (options_.inflation * options_.inflation);
      information_ += k * information;
      weighted_ += k * weighted;
      const Eigen::Matrix2d prior = options_.PriorInformation();
      error_ = (information_ + prior)
                   .ldlt()
                   .solve(weighted_ + prior * options_.prior);
      ++pairs_;
    }
  }
  reference_ = std::move(now);
  T_world_ref_ = T_world_cam;
}

}  // namespace vio
