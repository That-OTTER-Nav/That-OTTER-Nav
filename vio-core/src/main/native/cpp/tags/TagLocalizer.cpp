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
#include <map>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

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

}  // namespace

std::map<int, Pose> LoadTagLayout(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  const auto j = wpi::json::parse(in);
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
      detector_(std::make_unique<frc::AprilTagDetector>()) {
  if (camera_.intrinsics.size() != 4) {
    throw std::runtime_error("tag camera needs fu, fv, cu, cv");
  }
  fx_ = camera_.intrinsics[0];
  fy_ = camera_.intrinsics[1];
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
  auto results = detector_->Detect(img.cols, img.rows, img.cols, img.data);
  std::vector<TagDetection> out;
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
  std::vector<int> ids;
  for (const auto& d : detections) {
    if (!tags_.contains(d.id)) continue;
    ids.push_back(d.id);
    const auto c = Corners(d.id);
    for (int i = 0; i < 4; ++i) {
      world.push_back(c[i]);
      px.push_back(d.corners[i]);
    }
  }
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
  // Jacobian of the residuals in the body pose's right perturbation
  Eigen::MatrixXd J(m, 6);
  constexpr double eps = 1e-6;
  for (int i = 0; i < 6; ++i) {
    Vec6 xi = Vec6::Zero();
    xi[i] = eps;
    Eigen::VectorXd rp, rm;
    Residuals(T_wb * ExpSE3(xi), T_bc, world, obs, &rp);
    Residuals(T_wb * ExpSE3(-xi), T_bc, world, obs, &rm);
    J.col(i) = (rp - rm) / (2 * eps);
  }
  // Corner noise: the floor, or the residual's own spread if larger
  const double dof = std::max(m - 6, 1);
  const double sigma_px = std::max(options_.corner_sigma_px,
                                   std::sqrt(r.squaredNorm() / dof) * fx_);
  const double sigma = sigma_px / fx_;
  const Mat6 JtJ = J.transpose() * J;
  Eigen::FullPivLU<Mat6> lu(JtJ);
  if (!lu.isInvertible()) {
    res.rejected = "degenerate";
    return res;
  }
  Mat6 cov = sigma * sigma * lu.inverse();
  if (options_.map_sigma_m > 0.0) {
    // The map's error, in the body frame (the update's translation part)
    cov.bottomRightCorner<3, 3>() +=
        Mat3::Identity() * options_.map_sigma_m * options_.map_sigma_m;
  }
  cov = 0.5 * (cov + cov.transpose());
  res.measurement = PoseMeasurement{timestamp_ns, T_wb, cov};
  return res;
}

}  // namespace vio
