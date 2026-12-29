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
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "vio/StereoConfig.h"
#include "vio/frontend/FeatureTracker.h"
#include "vio/frontend/StereoMatcher.h"
#include "vio/imu/Imu.h"
#include "vio/math/Se3.h"

namespace vio {

// IMU readings between two images, summed up in the frame of the first
// (C. Forster et al., "On-Manifold Preintegration for Real-Time
// Visual-Inertial Odometry", IEEE T-RO 2017)
struct Preintegration {
  struct Noise {
    double gyro = 1e-3;   // rad/s/sqrt(Hz)
    double accel = 1e-2;  // m/s^2/sqrt(Hz)
    double gyro_scale = 0.0, gyro_misalignment = 0.0, scale_correlation_s = 1.0;
  };
  struct Step {
    Vec3 gyro, accel;
    double dt;
  };

  std::vector<Step> steps;  // kept, to join two intervals or integrate again
  Vec3 bg = Vec3::Zero(), ba = Vec3::Zero();  // the biases taken off
  double dt = 0.0;
  Mat3 R = Mat3::Identity();
  Vec3 v = Vec3::Zero(), p = Vec3::Zero();
  // How they change with the biases
  Mat3 R_bg = Mat3::Zero(), v_bg = Mat3::Zero(), v_ba = Mat3::Zero(),
       p_bg = Mat3::Zero(), p_ba = Mat3::Zero();
  Eigen::Matrix<double, 9, 9> covariance =
      Eigen::Matrix<double, 9, 9>::Zero();  // [rotation, velocity, position]

  void Integrate(const Vec3& gyro_bias, const Vec3& accel_bias,
                 const Noise& noise);
};

// Tightly coupled visual-inertial odometry: the last few views, the points
// seen in them and the IMU readings between them, solved together
// (Levenberg-Marquardt, points eliminated by the Schur complement). What leaves
// the window stays as a prior on what remains. The structure is that of
// VINS-Mono (T. Qin et al., IEEE T-RO 2018) and Basalt (V. Usenko et al., RA-L
// 2020); none of their code is used.
//
// It runs behind StereoOdometry, on its tracks, in a frame of its own that
// drifts.
class InertialWindow {
 public:
  struct Options {
    int frames = 16;
    int iterations = 4;
    double pixel_sigma = 0.5;      // px, a track's position
    double disparity_sigma = 1.0;  // px
    double huber = 2.0;            // sigmas
    double outlier = 5.0;          // sigmas: sightings past this are dropped
    // The last frame stays in the window as a view of its own when it moved
    // this far in the image (px, median, turning taken out), lost this share
    // of its points, or after this long
    double keyframe_px = 8.0;
    double keyframe_shared = 0.7;
    double keyframe_s = 0.25;
    // When a view leaves: put points that are still tracked into the prior
    // too, and start them again; else only drop that view of them
    bool consume_tracked = false;
    double period_s = 0.08;  // between solves
    // Only while no tag of the map has been seen for this long: with tags it
    // gains nothing. Longer than a search for tags takes. 0: always.
    double after_tags_s = 0.5;
    // A result that turns or moves this much faster or slower than the filter
    // did is refused, and the window begins again
    double max_turn_error_dps = 5.0;
    double max_speed_error = 0.5;  // m/s
    int min_points = 10;  // fewer in the new image: the motion is IMU alone

    bool Set(const std::string& name, double value);
  };

  struct State {
    Mat3 R = Mat3::Identity();  // world from body
    Vec3 p = Vec3::Zero(), v = Vec3::Zero();
    Vec3 bg = Vec3::Zero(), ba = Vec3::Zero();
  };
  // 1 sigma of the first state
  struct StartSigma {
    double tilt = 0.02, speed = 0.1, gyro_bias = 0.01, accel_bias = 0.1;
  };
  struct Sighting {
    int id;
    double u, v;
    double d;  // disparity (px), NaN: none. No DisparityError taken off.
  };
  struct Motion {
    Pose T_prev_curr;  // body, from the last result to this one
    int points = 0;    // that hold the new view
  };

  InertialWindow(const StereoCamera& camera, const Pose& T_body_cam,
                 const Options& options, const Preintegration::Noise& noise,
                 double gyro_bias_walk, double accel_bias_walk);

  // Begin again from this state at this view
  void Start(const State& state, const StartSigma& sigma,
             const std::vector<Sighting>& sightings);
  void Stop() { views_.clear(); }
  bool running() const { return !views_.empty(); }

  // The next image. `steps`: the IMU from the last image to this one.
  // `disparity`: see DisparityCalibrator. Nothing when the solution
  // broke down; the window has stopped then.
  std::optional<Motion> Add(const std::vector<Preintegration::Step>& steps,
                            const std::vector<Sighting>& sightings,
                            const DisparityError& disparity);

  const State& state() const { return views_.back().state; }
  size_t size() const { return views_.size(); }
  size_t points() const { return points_.size(); }

 private:
  static constexpr int kDim = 15;  // [rot, pos, vel, gyro bias, accel bias]
  struct View {
    int64_t id;
    State state;
    Preintegration imu;  // from the view before
    double time = 0.0;   // s
  };
  struct Observation {
    int64_t view;
    double u, v, d;
  };
  struct Point {
    std::vector<Observation> seen;
    Vec3 world = Vec3::Zero();
    bool placed = false;
  };
  struct Prior {
    Eigen::MatrixXd H;
    Eigen::VectorXd b;         // gradient at `at`
    std::vector<int64_t> ids;  // views it is about, kDim each
    std::vector<State> at;
  };

  int IndexOf(int64_t view) const;
  static Eigen::Matrix<double, kDim, 1> Difference(const State& at,
                                                   const State& x);
  static void Move(State* x, const Eigen::Matrix<double, kDim, 1>& dx);
  // A sighting's residual (in sigmas) and its derivatives; false behind the
  // camera
  bool Residual(const State& x, const Observation& o, const Vec3& world,
                Vec3* r, Eigen::Matrix<double, 3, 6>* J_view,
                Mat3* J_point) const;
  void AddImuFactor(int j, Eigen::MatrixXd* H, Eigen::VectorXd* b,
                    double* cost) const;
  void AddPrior(Eigen::MatrixXd* H, Eigen::VectorXd* b, double* cost) const;
  double Cost() const;
  bool Optimize();
  void Place();
  void DropOutliers();
  bool LastWasKeyframe() const;
  void RemoveLast();    // the view before the newest
  void RemoveOldest();  // into the prior
  static void Eliminate(Eigen::MatrixXd* H, Eigen::VectorXd* b, int at, int n);

  StereoCamera camera_;
  Pose T_body_cam_, T_cam_body_;
  Options options_;
  Preintegration::Noise noise_;
  double gyro_bias_walk_, accel_bias_walk_;
  std::vector<View> views_;
  std::unordered_map<int, Point> points_;
  Prior prior_;
  int64_t next_id_ = 0;
  DisparityError disparity_;
  Pose last_ = Pose::Identity();
};

}  // namespace vio
