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

#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "vio/fusion/Fusion.h"
#include "vio/math/Se3.h"
#include "vio/replay/Euroc.h"
#include "vio/tags/NapaDetector.h"

namespace frc {
class AprilTagDetector;
}  // namespace frc

// AprilTag field poses for the filters' UpdateFieldPose: tags detected in one
// camera's raw image with PhotonVision's detector settings, then one PnP over
// every known tag's corners against a WPILib field layout.
namespace vio {

struct TagDetection {
  int id = 0;
  // OpenCV convention (pixel centers at integers), detector corner order
  std::array<cv::Point2d, 4> corners;
  double decision_margin = 0.0;
};

class TagLocalizer {
 public:
  struct Options {
    std::string family = "tag36h11";
    // NAPA's detector (NapaDetector.h) instead of the AprilTag library's, whose
    // decimate and threads below then do nothing
    bool napa = true;
    // AprilTagPipelineSettings' defaults
    double decimate = 1.0;
    int threads = 1;
    double min_decision_margin = 35.0;
    int max_hamming = 0;
    // A single tag's two IPPE solutions: rejected when the better one's
    // reprojection error is above this share of the other's (PhotonVision's
    // pose ambiguity)
    double max_ambiguity = 0.2;
    // Corner noise floor (px); the covariance uses the larger of this and
    // the PnP's own residual
    double corner_sigma_px = 0.5;
    // Rejected above this RMS reprojection error (px): a misread or a map
    // error, not noise
    double max_rms_px = 4.0;
    // Added to the position covariance: the map's own error (m, 1 sigma)
    double map_sigma_m = 0.0;
    // How far each tag may be off its place on the map, 1 sigma: moved (m) and
    // turned (rad). Independent between tags, shared by a tag's four corners,
    // so it does not average out over them: a turned tag moves the camera's
    // position by that angle times the distance, and more tags in view help.
    double tag_sigma_m = 0.01;
    double tag_sigma_rad = 0.01745;  // 1 deg
  };

  // tags: id -> field-from-tag pose (WPILib tag frame: x out of the face)
  TagLocalizer(std::map<int, Pose> tags, double tag_size_m,
               const EurocSensor& camera, const Options& options);
  TagLocalizer(std::map<int, Pose> tags, double tag_size_m,
               const EurocSensor& camera)
      : TagLocalizer(std::move(tags), tag_size_m, camera, Options{}) {}
  ~TagLocalizer();
  TagLocalizer(const TagLocalizer&) = delete;
  TagLocalizer& operator=(const TagLocalizer&) = delete;

  // From a dataset's field.json and photonvision.json (tag_size_m), for its
  // cam0. Returns nothing without field.json.
  static std::unique_ptr<TagLocalizer> ForDataset(const EurocDataset& dataset,
                                                  const Options& options);

  // Tags in a grayscale image, after the margin and hamming filters
  std::vector<TagDetection> Detect(const cv::Mat& gray) const;

  // How well the known tags are seen: what a tag pose's error may depend on
  struct View {
    double distance_m = 0.0;   // to the nearest tag
    double edge_px = 0.0;      // mean tag edge, of the largest tag
    double incidence_deg = 0;  // angle off the tag's normal, same tag
    double spread_px = 0.0;    // largest distance between any two corners
    double radius = 0.0;       // farthest corner from the principal point, as
                               // a share of the half diagonal
    double margin = 0.0;       // weakest decision margin
  };

  struct Result {
    View view;
    std::optional<PoseMeasurement> measurement;
    int detections = 0;  // after the filters
    int known = 0;       // of those, in the layout
    double rms_px = 0.0;
    double ambiguity = 0.0;  // single tag only
    // 1-sigma yaw (about the field's vertical) the corners give, with a
    // measurement (rad)
    double yaw_sigma = 0.0;
    double sigma_px = 0.0;  // the corner noise taken for its covariance
    std::string rejected;   // why no measurement, when known > 0
  };

  // The body's field pose from the tags in one image (camera = this
  // localizer's), with covariance (right perturbation, [rot; trans])
  Result Localize(int64_t timestamp_ns, const cv::Mat& gray) const;
  Result Localize(int64_t timestamp_ns,
                  const std::vector<TagDetection>& detections) const;

  // The body's field position alone, with its rotation known (the filter's,
  // so the gyro's). One tag is enough and it has no two-fold ambiguity.
  // Nothing when no tag is known or the corners don't fit that rotation.
  std::optional<PositionMeasurement> LocalizePosition(
      int64_t timestamp_ns, const std::vector<TagDetection>& detections,
      const Mat3& R_world_body) const;

  // What the corners say about a pose already known roughly: the pose that
  // explains them best, by their slope at T_world_body. Far tags barely fix
  // the rotation, so a pose found from them alone, as Localize does, lands
  // meters away, mostly to one side, and averaging many keeps that error. A
  // filter that takes this one instead weighs the corners against all it
  // knows, its tilt first. Nothing when a tag would be behind the camera.
  std::optional<PoseMeasurement> LocalizeNear(
      int64_t timestamp_ns, const std::vector<TagDetection>& detections,
      const Pose& T_world_body, double sigma_px) const;

  // The four corners of a tag in the field frame, detector order
  std::array<Vec3, 4> Corners(int id) const;
  const std::map<int, Pose>& tags() const { return tags_; }

 private:
  // The least-squares step (right perturbation) from T_wb towards what the
  // corners show, and its covariance. False when they don't fix the pose.
  bool Solve(const Pose& T_wb, const std::vector<Vec3>& world,
             const std::vector<cv::Point2d>& obs, const std::vector<int>& ids,
             double sigma_px, Vec6* step, Mat6* cov) const;
  std::vector<cv::Point2d> Normalize(const std::vector<cv::Point2d>& px) const;
  // Field corners and pixels of the tags in the layout; returns their ids
  View Describe(const Pose& T_world_cam,
                const std::vector<TagDetection>& detections) const;
  std::vector<int> KnownCorners(const std::vector<TagDetection>& detections,
                                std::vector<Vec3>* world,
                                std::vector<cv::Point2d>* px) const;

  std::map<int, Pose> tags_;
  double size_;
  EurocSensor camera_;
  Options options_;
  double fx_, fy_;
  // One of the two, as Options::napa says
  std::unique_ptr<frc::AprilTagDetector> detector_;
  std::unique_ptr<NapaDetector> napa_;
};

// field.json (WPILib AprilTagFieldLayout) -> id -> field-from-tag pose
std::map<int, Pose> LoadTagLayout(const std::string& path);
std::map<int, Pose> ParseTagLayout(const std::string& json);

}  // namespace vio
