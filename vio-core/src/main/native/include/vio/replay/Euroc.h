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

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "vio/imu/Imu.h"
#include "vio/math/Se3.h"

// Datasets in the EuRoC MAV / ASL layout (devTools/datasets/FORMAT.md):
// reading them for replay, and writing them (the synthetic test datasets).
namespace vio {

// A sensor.yaml: the EuRoC/Kalibr fields photonvision-vio uses. Fields a
// file does not have keep these defaults.
struct EurocSensor {
  std::string sensor_type;  // "camera" or "imu"
  double rate_hz = 0.0;
  Pose T_BS = Pose::Identity();  // sensor -> body
  // camera
  std::string camera_model = "pinhole";
  std::vector<double> intrinsics;  // fu, fv, cu, cv
  std::string distortion_model = "radial-tangential";
  std::vector<double> distortion_coefficients;
  int width = 0, height = 0;
  // imu
  double gyroscope_noise_density = 0.0;
  double gyroscope_random_walk = 0.0;
  double accelerometer_noise_density = 0.0;
  double accelerometer_random_walk = 0.0;

  // A small YAML reader for these flat files only (EuRoC writes T_BS as a
  // multi-line OpenCV matrix). Throws std::runtime_error if the file cannot
  // be read or a present field does not parse.
  static EurocSensor Load(const std::string& path);
  void Save(const std::string& path) const;
};

struct GroundTruth {
  int64_t timestamp_ns = 0;
  Pose T_world_body = Pose::Identity();
  std::optional<Vec3> velocity;
};

struct StereoFrame {
  int64_t timestamp_ns = 0;
  std::string left_path, right_path;
};

class EurocDataset {
 public:
  // root holds mav0/. Throws std::runtime_error without cam0 and cam1.
  explicit EurocDataset(const std::string& root);

  const std::string& root() const { return root_; }
  const EurocSensor& cam0() const { return cam0_; }
  const EurocSensor& cam1() const { return cam1_; }
  const std::optional<EurocSensor>& imu0() const { return imu0_; }
  // Frames whose left and right images share a timestamp, in time order
  const std::vector<StereoFrame>& frames() const { return frames_; }
  const std::vector<ImuSample>& imu() const { return imu_; }
  const std::vector<GroundTruth>& groundTruth() const { return gt_; }
  // The "imu_model" of photonvision.json, if any
  const std::optional<std::string>& imuModel() const { return imu_model_; }

  // Grayscale images of a frame
  cv::Mat Left(const StereoFrame& f) const;
  cv::Mat Right(const StereoFrame& f) const;

 private:
  std::string root_;
  EurocSensor cam0_, cam1_;
  std::optional<EurocSensor> imu0_;
  std::vector<StereoFrame> frames_;
  std::vector<ImuSample> imu_;
  std::vector<GroundTruth> gt_;
  std::optional<std::string> imu_model_;
};

// Writes a dataset in the same layout, one sample at a time
class EurocWriter {
 public:
  // Creates root/mav0/... (root must not hold a dataset already).
  EurocWriter(const std::string& root, const EurocSensor& cam0,
              const EurocSensor& cam1, const std::optional<EurocSensor>& imu0,
              const std::string& photonvision_json);
  ~EurocWriter();
  EurocWriter(const EurocWriter&) = delete;
  EurocWriter& operator=(const EurocWriter&) = delete;

  void AddFrame(int64_t timestamp_ns, const cv::Mat& left,
                const cv::Mat& right);
  void AddImu(const ImuSample& sample);
  void AddGroundTruth(const GroundTruth& gt);

 private:
  struct Files;
  std::string root_;
  Files* files_;
};

}  // namespace vio
