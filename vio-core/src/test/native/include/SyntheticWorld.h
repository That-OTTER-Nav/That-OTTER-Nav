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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "vio/Frames.h"
#include "vio/StereoConfig.h"
#include "vio/math/Se3.h"

// A renderable test world with exact ground truth: a textured room, a smooth
// robot path through it, and a stereo camera on the robot. Used to check
// visual odometry and the filters without datasets.
namespace vio::test {

// Room [-hx, hx] x [-hy, hy] x [0, h] in the world frame (z up), every
// surface covered in blocky multi-scale noise: plenty of corners for FAST and
// texture for KLT.
struct Room {
  double hx = 4.0, hy = 3.0, h = 3.0;

  static double CellValue(int64_t a, int64_t b, int surface, int octave) {
    uint64_t x =
        static_cast<uint64_t>(a) * 0x9E3779B97F4A7C15ull ^
        static_cast<uint64_t>(b) * 0xC2B2AE3D27D4EB4Full ^
        static_cast<uint64_t>(surface * 31 + octave) * 0x165667B19E3779F9ull;
    x ^= x >> 33;
    x *= 0xFF51AFD7ED558CCDull;
    x ^= x >> 33;
    x *= 0xC4CEB9FE1A85EC53ull;
    x ^= x >> 33;
    return static_cast<double>(x & 0xFFFF) / 65535.0;
  }

  static double Texture(double a, double b, int surface) {
    constexpr double kSizes[3] = {0.40, 0.15, 0.06};
    constexpr double kWeights[3] = {0.45, 0.35, 0.20};
    double v = 0.0;
    for (int o = 0; o < 3; ++o) {
      v += kWeights[o] *
           CellValue(static_cast<int64_t>(std::floor(a / kSizes[o])),
                     static_cast<int64_t>(std::floor(b / kSizes[o])), surface,
                     o);
    }
    return v;
  }

  // Brightness seen along a ray from inside the room
  double Shade(const Vec3& o, const Vec3& d) const {
    double t_best = std::numeric_limits<double>::infinity();
    int axis = -1;
    bool positive = false;
    const double lo[3] = {-hx, -hy, 0.0}, hi[3] = {hx, hy, h};
    for (int i = 0; i < 3; ++i) {
      if (std::abs(d[i]) < 1e-12) continue;
      const bool pos = d[i] > 0.0;
      const double t = ((pos ? hi[i] : lo[i]) - o[i]) / d[i];
      if (t > 0.0 && t < t_best) {
        t_best = t;
        axis = i;
        positive = pos;
      }
    }
    if (axis < 0) return 0.0;
    const Vec3 p = o + t_best * d;
    const int surface = axis * 2 + (positive ? 1 : 0);
    const int a = (axis + 1) % 3, b = (axis + 2) % 3;
    return Texture(p[a], p[b], surface);
  }
};

// Smooth path, about 1.5 m/s with turns, plus optional vibration. Body frame:
// x forward, y left, z up.
struct Path {
  double vibration = 0.0;  // amplitude (m) of a 13 Hz vertical shake

  Pose At(double t) const {
    const double x = 2.2 * std::sin(0.45 * t);
    const double y = 1.4 * std::sin(0.9 * t);
    const double z =
        0.6 + vibration * std::sin(2.0 * 3.141592653589793 * 13.0 * t);
    const double dx = 2.2 * 0.45 * std::cos(0.45 * t);
    const double dy = 1.4 * 0.9 * std::cos(0.9 * t);
    const double yaw = std::atan2(dy, dx);
    const double roll = 0.03 * std::sin(1.7 * t);
    const double pitch = 0.02 * std::sin(1.3 * t + 0.5);
    Pose T = Pose::Identity();
    T.linear() = (Eigen::AngleAxisd(yaw, Vec3::UnitZ()) *
                  Eigen::AngleAxisd(pitch, Vec3::UnitY()) *
                  Eigen::AngleAxisd(roll, Vec3::UnitX()))
                     .toRotationMatrix();
    T.translation() = Vec3(x, y, z);
    return T;
  }

  // Body angular velocity (rad/s) and world acceleration (m/s^2), by central
  // differences
  Vec3 AngularVelocityBody(double t) const {
    constexpr double h = 1e-4;
    const Mat3 R0 = At(t - h).linear(), R1 = At(t + h).linear();
    return LogSO3(R0.transpose() * R1) / (2.0 * h);
  }
  Vec3 AccelerationWorld(double t) const {
    constexpr double h = 1e-3;
    return (At(t + h).translation() - 2.0 * At(t).translation() +
            At(t - h).translation()) /
           (h * h);
  }
};

// A forward-looking rectified stereo camera on the robot
struct StereoRig {
  StereoCamera camera{250.0, 250.0, 188.0, 120.0, 0.12, 376, 240};
  // Robot-to-camera (WPILib camera frame): 0.2 m forward, 0.1 m up, tilted
  // 10 degrees up
  Pose T_body_camera = [] {
    Pose T = Pose::Identity();
    T.linear() = Eigen::AngleAxisd(-0.17, Vec3::UnitY()).toRotationMatrix();
    T.translation() = Vec3(0.2, 0.0, 0.1);
    return T;
  }();

  Pose BodyFromLeftOptical() const { return BodyFromOptical(T_body_camera); }

  // Render the left (right = false) or right image for a body pose
  cv::Mat Render(const Room& room, const Pose& T_world_body, bool right) const {
    Pose T_world_optical = T_world_body * BodyFromLeftOptical();
    if (right) {
      Pose shift = Pose::Identity();
      shift.translation() = Vec3(camera.baseline, 0.0, 0.0);
      T_world_optical = T_world_optical * shift;
    }
    const Mat3 R = T_world_optical.linear();
    const Vec3 o = T_world_optical.translation();
    cv::Mat img(camera.height, camera.width, CV_8UC1);
    for (int v = 0; v < camera.height; ++v) {
      auto* row = img.ptr<uchar>(v);
      for (int u = 0; u < camera.width; ++u) {
        double sum = 0.0;  // 2x2 supersampling against aliasing
        for (int s = 0; s < 4; ++s) {
          const double su = u + 0.25 + 0.5 * (s & 1);
          const double sv = v + 0.25 + 0.5 * (s >> 1);
          const Vec3 d = R * Vec3((su - camera.cx) / camera.fx,
                                  (sv - camera.cy) / camera.fy, 1.0);
          sum += room.Shade(o, d);
        }
        row[u] = static_cast<uchar>(
            std::clamp(20.0 + 215.0 * sum / 4.0, 0.0, 255.0));
      }
    }
    cv::GaussianBlur(img, img, cv::Size(3, 3), 0.6);
    return img;
  }
};

}  // namespace vio::test
