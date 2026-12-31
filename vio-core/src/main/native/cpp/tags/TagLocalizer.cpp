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

#include "vio/tags/TagLocalizer.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/QR>
#include <frc/apriltag/AprilTagDetector.h>
#include <opencv2/calib3d.hpp>
#include <units/angle.h>
#include <wpi/json.h>

namespace vio {

namespace {

Pose FromCv(const cv::Mat& rvec, const cv::Mat& tvec) {
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  Pose T = Pose::Identity();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) T.linear()(i, j) = R.at<double>(i, j);
    T.translation()[i] = tvec.at<double>(i);
  }
  return T;
}

void ToCv(const Pose& T, cv::Mat* rvec, cv::Mat* tvec) {
  cv::Mat R(3, 3, CV_64F);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) R.at<double>(i, j) = T.linear()(i, j);
  }
  cv::Rodrigues(R, *rvec);
  *tvec = (cv::Mat_<double>(3, 1) << T.translation()[0], T.translation()[1],
           T.translation()[2]);
}

// Normalized-plane residuals of field points seen from body pose T_wb
void Residuals(const Pose& T_wb, const Pose& T_bc,
               const std::vector<Vec3>& world,
               const std::vector<cv::Point2d>& obs, Eigen::VectorXd* r) {
  const Pose T_cw = (T_wb * T_bc).inverse();
  r->resize(2 * world.size());
  for (size_t i = 0; i < world.size(); ++i) {
    const Vec3 p = T_cw * world[i];
    (*r)[2 * i] = p.x() / p.z() - obs[i].x;
    (*r)[2 * i + 1] = p.y() / p.z() - obs[i].y;
  }
}

// The corners of tag k (four from 4 k on) with the tag moved by xi, a right
// perturbation [rot; trans] of its map pose
std::vector<Vec3> MoveTag(std::vector<Vec3> world, size_t k, const Pose& tag,
                          const Vec6& xi) {
  const Pose moved = tag * ExpSE3(xi) * tag.inverse();
  for (size_t i = 4 * k; i < 4 * k + 4; ++i) world[i] = moved * world[i];
  return world;
}

// Camera position in the field from normalized observations, with its rotation
// known: linear in the position, reweighted by depth so that it minimizes the
// reprojection error. Returns false when a point is not in front.
bool SolvePosition(const std::vector<Vec3>& world,
                   const std::vector<cv::Point2d>& obs, const Mat3& R_wc,
                   Vec3* c, Mat3* JtJ, double* squared_error) {
  const int n = static_cast<int>(world.size());
  const Mat3 R_cw = R_wc.transpose();
  Eigen::MatrixXd A(2 * n, 3);
  Eigen::VectorXd b(2 * n);
  for (int i = 0; i < n; ++i) {
    A.row(2 * i) = obs[i].x * R_cw.row(2) - R_cw.row(0);
    A.row(2 * i + 1) = obs[i].y * R_cw.row(2) - R_cw.row(1);
    b.segment<2>(2 * i) = A.middleRows<2>(2 * i) * world[i];
  }
  Eigen::VectorXd w = Eigen::VectorXd::Ones(2 * n);
  for (int k = 0; k < 5; ++k) {
    const Eigen::MatrixXd Aw = w.asDiagonal() * A;
    const Eigen::VectorXd bw = w.asDiagonal() * b;
    const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(Aw);
    if (qr.rank() < 3) return false;
    *c = qr.solve(bw);
    for (int i = 0; i < n; ++i) {
      const double z = R_cw.row(2).dot(world[i] - *c);
      if (z < 0.05) return false;
      w.segment<2>(2 * i).setConstant(1.0 / z);
    }
  }
  const Eigen::MatrixXd J = w.asDiagonal() * A;
  *JtJ = J.transpose() * J;
  *squared_error = (w.asDiagonal() * (A * *c - b)).squaredNorm();
  return true;
}

}  // namespace

std::map<int, Pose> LoadTagLayout(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  return ParseTagLayout(
      {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()});
}

std::map<int, Pose> ParseTagLayout(const std::string& json) {
  const auto j = wpi::json::parse(json);
  std::map<int, Pose> tags;
  for (const auto& t : j.at("tags")) {
    const auto& tr = t.at("pose").at("translation");
    const auto& q = t.at("pose").at("rotation").at("quaternion");
    Pose T = Pose::Identity();
    T.linear() =
        Eigen::Quaterniond(q.at("W").get<double>(), q.at("X").get<double>(),
                           q.at("Y").get<double>(), q.at("Z").get<double>())
            .normalized()
            .toRotationMatrix();
    T.translation() = Vec3(tr.at("x").get<double>(), tr.at("y").get<double>(),
                           tr.at("z").get<double>());
    tags[t.at("ID").get<int>()] = T;
  }
  return tags;
}

TagLocalizer::TagLocalizer(std::map<int, Pose> tags, double tag_size_m,
                           const EurocSensor& camera, const Options& options)
    : tags_(std::move(tags)),
      size_(tag_size_m),
      camera_(camera),
      options_(options),
      detector_(options.napa ? nullptr
                             : std::make_unique<frc::AprilTagDetector>()),
      napa_(options.napa ? std::make_unique<NapaDetector>(options.family,
                                                          options.max_hamming)
                         : nullptr) {
  if (camera_.intrinsics.size() != 4) {
    throw std::runtime_error("tag camera needs fu, fv, cu, cv");
  }
  fx_ = camera_.intrinsics[0];
  fy_ = camera_.intrinsics[1];
  if (!detector_) return;
  // As PhotonVision's AprilTagPipeline sets them
  if (!detector_->AddFamily(options_.family, options_.max_hamming)) {
    throw std::runtime_error("unknown tag family " + options_.family);
  }
  frc::AprilTagDetector::Config cfg;
  cfg.numThreads = options_.threads;
  cfg.refineEdges = true;
  cfg.quadSigma = 0.0f;
  cfg.quadDecimate = static_cast<float>(options_.decimate);
  detector_->SetConfig(cfg);
  frc::AprilTagDetector::QuadThresholdParameters q;
  q.minClusterPixels = 5;
  q.maxNumMaxima = 10;
  q.criticalAngle = units::radian_t{45.0 * std::numbers::pi / 180.0};
  q.maxLineFitMSE = 10.0f;
  q.minWhiteBlackDiff = 5;
  q.deglitch = false;
  detector_->SetQuadThresholdParameters(q);
}

TagLocalizer::~TagLocalizer() = default;

std::unique_ptr<TagLocalizer> TagLocalizer::ForDataset(
    const EurocDataset& dataset, const Options& options) {
  namespace fs = std::filesystem;
  const fs::path field = fs::path(dataset.root()) / "field.json";
  if (!fs::exists(field)) return nullptr;
  double size = 0.1651;  // FRC 2024+
  const fs::path meta = fs::path(dataset.root()) / "photonvision.json";
  if (fs::exists(meta)) {
    std::ifstream in(meta);
    const auto j = wpi::json::parse(in);
    if (j.contains("tag_size_m") && j.at("tag_size_m").is_number()) {
      size = j.at("tag_size_m").get<double>();
    }
  }
  Options o = options;
  if (fs::exists(meta)) {
    std::ifstream in(meta);
    const auto j = wpi::json::parse(in);
    if (j.contains("tag_family") && j.at("tag_family").is_string()) {
      o.family = j.at("tag_family").get<std::string>();
    }
  }
  return std::make_unique<TagLocalizer>(LoadTagLayout(field.string()), size,
                                        dataset.cam0(), o);
}

std::vector<TagDetection> TagLocalizer::Detect(const cv::Mat& gray) const {
  cv::Mat img = gray;
  if (!img.isContinuous() || img.type() != CV_8UC1) {
    if (img.type() != CV_8UC1) {
      throw std::runtime_error("TagLocalizer::Detect needs 8-bit grayscale");
    }
    img = gray.clone();
  }
  std::vector<TagDetection> out;
  if (napa_) {
    for (const NapaDetector::Tag& d : napa_->Detect(img)) {
      if (d.decision_margin < options_.min_decision_margin) continue;
      TagDetection t;
      t.id = d.id;
      t.decision_margin = d.decision_margin;
      t.corners = d.corners;
      out.push_back(t);
    }
    return out;
  }
  auto results = detector_->Detect(img.cols, img.rows, img.cols, img.data);
  for (const auto* d : results) {
    if (d->GetDecisionMargin() < options_.min_decision_margin ||
        d->GetHamming() > options_.max_hamming) {
      continue;
    }
    TagDetection t;
    t.id = d->GetId();
    t.decision_margin = d->GetDecisionMargin();
    // The AprilTag library puts pixel centers at half-integers; OpenCV and
    // the calibration at integers (as AprilTagDetectionPipe converts them)
    for (int i = 0; i < 4; ++i) {
      t.corners[i] = {d->GetCorner(i).x - 0.5, d->GetCorner(i).y - 0.5};
    }
    out.push_back(t);
  }
  return out;
}

std::array<Vec3, 4> TagLocalizer::Corners(int id) const {
  const Pose& T = tags_.at(id);
  const double h = size_ / 2.0;
  // Detector order in the WPILib tag frame (x out of the face, y left, z up)
  return {T * Vec3(0, -h, -h), T * Vec3(0, h, -h), T * Vec3(0, h, h),
          T * Vec3(0, -h, h)};
}

std::vector<cv::Point2d> TagLocalizer::Normalize(
    const std::vector<cv::Point2d>& px) const {
  const cv::Matx33d K(fx_, 0, camera_.intrinsics[2], 0, fy_,
                      camera_.intrinsics[3], 0, 0, 1);
  std::vector<double> d = camera_.distortion_coefficients;
  std::vector<cv::Point2d> out;
  if (camera_.distortion_model == "equidistant") {
    d.resize(4, 0.0);
    cv::fisheye::undistortPoints(px, out, K, d);
  } else {
    cv::undistortPoints(
        px, out, K, d, cv::noArray(), cv::noArray(),
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30,
                         1e-10));
  }
  return out;
}

TagLocalizer::View TagLocalizer::Describe(
    const Pose& T_world_cam,
    const std::vector<TagDetection>& detections) const {
  View v;
  v.distance_m = v.margin = std::numeric_limits<double>::infinity();
  std::vector<cv::Point2d> px;
  const cv::Point2d center(camera_.intrinsics[2], camera_.intrinsics[3]);
  const double half =
      0.5 * std::hypot(camera_.width, static_cast<double>(camera_.height));
  for (const auto& d : detections) {
    const auto it = tags_.find(d.id);
    if (it == tags_.end()) continue;
    const Vec3 ray = T_world_cam.translation() - it->second.translation();
    v.distance_m = std::min(v.distance_m, ray.norm());
    v.margin = std::min(v.margin, d.decision_margin);
    double edge = 0.0;
    for (int i = 0; i < 4; ++i) {
      edge += 0.25 * cv::norm(d.corners[i] - d.corners[(i + 1) % 4]);
      px.push_back(d.corners[i]);
      v.radius = std::max(v.radius, cv::norm(d.corners[i] - center) / half);
    }
    if (edge > v.edge_px) {
      v.edge_px = edge;
      v.incidence_deg =
          std::acos(std::clamp(it->second.linear().col(0).dot(ray.normalized()),
                               -1.0, 1.0)) *
          180.0 / std::numbers::pi;
    }
  }
  for (size_t i = 0; i < px.size(); ++i) {
    for (size_t j = 0; j < i; ++j) {
      v.spread_px = std::max(v.spread_px, cv::norm(px[i] - px[j]));
    }
  }
  return v;
}

std::vector<int> TagLocalizer::KnownCorners(
    const std::vector<TagDetection>& detections, std::vector<Vec3>* world,
    std::vector<cv::Point2d>* px) const {
  std::vector<int> ids;
  for (const auto& d : detections) {
    if (!tags_.contains(d.id)) continue;
    ids.push_back(d.id);
    const auto c = Corners(d.id);
    for (int i = 0; i < 4; ++i) {
      world->push_back(c[i]);
      px->push_back(d.corners[i]);
    }
  }
  return ids;
}

std::optional<PositionMeasurement> TagLocalizer::LocalizePosition(
    int64_t timestamp_ns, const std::vector<TagDetection>& detections,
    const Mat3& R_world_body) const {
  std::vector<Vec3> world;
  std::vector<cv::Point2d> px;
  const std::vector<int> ids = KnownCorners(detections, &world, &px);
  if (ids.empty()) return std::nullopt;
  const std::vector<cv::Point2d> obs = Normalize(px);
  Mat3 JtJ;
  double e2 = 0.0;
  // The body's position for a body rotation
  auto solve = [&](const Mat3& R, Vec3* p) {
    Vec3 c;
    if (!SolvePosition(world, obs, R * camera_.T_BS.linear(), &c, &JtJ, &e2)) {
      return false;
    }
    *p = c - R * camera_.T_BS.translation();
    return true;
  };
  PositionMeasurement m;
  m.timestamp_ns = timestamp_ns;
  constexpr double eps = 1e-4;
  for (int i = 0; i < 3; ++i) {
    Vec3 plus, minus;
    if (!solve(R_world_body * ExpSO3(eps * Vec3::Unit(i)), &plus) ||
        !solve(R_world_body * ExpSO3(-eps * Vec3::Unit(i)), &minus)) {
      return std::nullopt;
    }
    m.d_rotation.col(i) = (plus - minus) / (2 * eps);
  }
  if (!solve(R_world_body, &m.p_world_body)) return std::nullopt;
  if (std::sqrt(e2 / world.size()) * fx_ > options_.max_rms_px) {
    return std::nullopt;
  }
  const double dof = 2.0 * world.size() - 3.0;
  const double sigma =
      std::max(options_.corner_sigma_px / fx_, std::sqrt(e2 / dof));
  m.covariance = sigma * sigma * JtJ.inverse() +
                 Mat3::Identity() * options_.map_sigma_m * options_.map_sigma_m;
  if (options_.tag_sigma_m > 0.0 || options_.tag_sigma_rad > 0.0) {
    const std::vector<Vec3> mapped = world;
    for (size_t k = 0; k < ids.size(); ++k) {
      Eigen::Matrix<double, 3, 6> A;
      for (int i = 0; i < 6; ++i) {
        Vec6 xi = Vec6::Zero();
        xi[i] = eps;
        Vec3 plus, minus;
        world = MoveTag(mapped, k, tags_.at(ids[k]), xi);
        const bool ok = solve(R_world_body, &plus);
        world = MoveTag(mapped, k, tags_.at(ids[k]), -xi);
        if (!ok || !solve(R_world_body, &minus)) return std::nullopt;
        A.col(i) = (plus - minus) / (2 * eps) *
                   (i < 3 ? options_.tag_sigma_rad : options_.tag_sigma_m);
      }
      m.covariance += A * A.transpose();
    }
  }
  m.covariance = 0.5 * (m.covariance + m.covariance.transpose()).eval();
  return m;
}

bool TagLocalizer::Solve(const Pose& T_wb, const std::vector<Vec3>& world,
                         const std::vector<cv::Point2d>& obs,
                         const std::vector<int>& ids, double sigma_px,
                         Vec6* step, Mat6* cov) const {
  const Pose& T_bc = camera_.T_BS;
  Eigen::VectorXd r, rp, rm;
  Residuals(T_wb, T_bc, world, obs, &r);
  const int m = static_cast<int>(r.size());
  // Jacobian of the residuals in the body pose's right perturbation
  Eigen::MatrixXd J(m, 6);
  constexpr double eps = 1e-6;
  for (int i = 0; i < 6; ++i) {
    Vec6 xi = Vec6::Zero();
    xi[i] = eps;
    Residuals(T_wb * ExpSE3(xi), T_bc, world, obs, &rp);
    Residuals(T_wb * ExpSE3(-xi), T_bc, world, obs, &rm);
    J.col(i) = (rp - rm) / (2 * eps);
  }
  const Mat6 JtJ = J.transpose() * J;
  Eigen::FullPivLU<Mat6> lu(JtJ);
  if (!lu.isInvertible()) return false;
  *step = -lu.solve(J.transpose() * r);
  const double sigma = sigma_px / fx_;
  *cov = sigma * sigma * lu.inverse();
  if (options_.tag_sigma_m > 0.0 || options_.tag_sigma_rad > 0.0) {
    // Each tag's placement error, carried through the least-squares solution
    const Eigen::MatrixXd solve = lu.inverse() * J.transpose();
    for (size_t k = 0; k < ids.size(); ++k) {
      Eigen::MatrixXd Jt(m, 6);
      for (int i = 0; i < 6; ++i) {
        Vec6 xi = Vec6::Zero();
        xi[i] = eps;
        Residuals(T_wb, T_bc, MoveTag(world, k, tags_.at(ids[k]), xi), obs,
                  &rp);
        Residuals(T_wb, T_bc, MoveTag(world, k, tags_.at(ids[k]), -xi), obs,
                  &rm);
        Jt.col(i) = (rp - rm) / (2 * eps) *
                    (i < 3 ? options_.tag_sigma_rad : options_.tag_sigma_m);
      }
      const Mat6 A = solve * Jt;
      *cov += A * A.transpose();
    }
  }
  if (options_.map_sigma_m > 0.0) {
    // The map's error, in the body frame (the update's translation part)
    cov->bottomRightCorner<3, 3>() +=
        Mat3::Identity() * options_.map_sigma_m * options_.map_sigma_m;
  }
  *cov = 0.5 * (*cov + cov->transpose()).eval();
  return step->allFinite() && cov->allFinite();
}

std::optional<PoseMeasurement> TagLocalizer::LocalizeNear(
    int64_t timestamp_ns, const std::vector<TagDetection>& detections,
    const Pose& T_world_body, double sigma_px) const {
  std::vector<Vec3> world;
  std::vector<cv::Point2d> px;
  const std::vector<int> ids = KnownCorners(detections, &world, &px);
  if (ids.empty()) return std::nullopt;
  const Pose T_cw = (T_world_body * camera_.T_BS).inverse();
  for (const Vec3& p : world) {
    if ((T_cw * p).z() < 0.05) return std::nullopt;
  }
  Vec6 step;
  Mat6 cov;
  if (!Solve(T_world_body, world, Normalize(px), ids, sigma_px, &step, &cov)) {
    return std::nullopt;
  }
  return PoseMeasurement{timestamp_ns, Rigid(T_world_body * ExpSE3(step)), cov};
}

TagLocalizer::Result TagLocalizer::Localize(int64_t timestamp_ns,
                                            const cv::Mat& gray) const {
  return Localize(timestamp_ns, Detect(gray));
}

TagLocalizer::Result TagLocalizer::Localize(
    int64_t timestamp_ns, const std::vector<TagDetection>& detections) const {
  Result res;
  res.detections = static_cast<int>(detections.size());
  std::vector<Vec3> world;
  std::vector<cv::Point2d> px;
  const std::vector<int> ids = KnownCorners(detections, &world, &px);
  res.known = static_cast<int>(ids.size());
  if (ids.empty()) return res;
  const std::vector<cv::Point2d> obs = Normalize(px);

  // Camera pose from the field points, in the normalized camera (K = I)
  std::vector<cv::Point3d> obj;
  for (const auto& p : world) obj.emplace_back(p.x(), p.y(), p.z());
  const cv::Mat I = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat rvec, tvec;
  if (ids.size() == 1) {
    // IPPE needs the tag's own frame: solve there, then move to the field
    const double h = size_ / 2.0;
    const std::vector<cv::Point3d> square = {
        {-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
    // IPPE's square frame (its corner order: (-h, h), (h, h), (h, -h),
    // (-h, -h)) in WPILib's tag frame, so that each square corner lands on
    // the detector corner of the same index
    Pose T_wpilib_square = Pose::Identity();
    T_wpilib_square.linear() << 0, 0, -1, 1, 0, 0, 0, -1, 0;
    std::vector<cv::Mat> rv, tv;
    cv::Mat errs;
    cv::solvePnPGeneric(square, obs, I, cv::noArray(), rv, tv, false,
                        cv::SOLVEPNP_IPPE_SQUARE, cv::noArray(), cv::noArray(),
                        errs);
    if (rv.empty()) {
      res.rejected = "pnp failed";
      return res;
    }
    if (rv.size() > 1) {
      const double e0 = errs.at<double>(0), e1 = errs.at<double>(1);
      res.ambiguity = e0 / std::max(e1, 1e-12);
      if (res.ambiguity > options_.max_ambiguity) {
        res.rejected = "ambiguous";
        return res;
      }
    }
    const Pose T_cam_square = FromCv(rv[0], tv[0]);
    const Pose T_cam_world =
        T_cam_square * T_wpilib_square.inverse() * tags_.at(ids[0]).inverse();
    ToCv(T_cam_world, &rvec, &tvec);
  } else {
    if (!cv::solvePnP(obj, obs, I, cv::noArray(), rvec, tvec, false,
                      cv::SOLVEPNP_SQPNP)) {
      res.rejected = "pnp failed";
      return res;
    }
  }
  cv::solvePnPRefineLM(obj, obs, I, cv::noArray(), rvec, tvec);
  const Pose T_cw = FromCv(rvec, tvec);
  const Pose T_bc = camera_.T_BS;
  const Pose T_wb = Rigid(T_cw.inverse() * T_bc.inverse());

  Eigen::VectorXd r;
  Residuals(T_wb, T_bc, world, obs, &r);
  const int m = static_cast<int>(r.size());
  res.rms_px = std::sqrt(r.squaredNorm() / (m / 2)) * fx_;
  if (res.rms_px > options_.max_rms_px) {
    res.rejected = "reprojection error";
    return res;
  }
  // Corner noise: the floor, or the residual's own spread if larger
  const double dof = std::max(m - 6, 1);
  res.sigma_px = std::max(options_.corner_sigma_px,
                          std::sqrt(r.squaredNorm() / dof) * fx_);
  Vec6 step;
  Mat6 cov;
  if (!Solve(T_wb, world, obs, ids, res.sigma_px, &step, &cov)) {
    res.rejected = "degenerate";
    return res;
  }
  const Vec3 up = T_wb.linear().transpose() * Vec3::UnitZ();
  res.yaw_sigma = std::sqrt(up.dot(cov.topLeftCorner<3, 3>() * up));
  res.view = Describe(Rigid(T_wb * T_bc), detections);
  res.measurement = PoseMeasurement{timestamp_ns, T_wb, cov};
  return res;
}

}  // namespace vio
