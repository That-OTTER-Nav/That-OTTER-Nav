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

#include "vio/calib/LevelCalibration.h"

#include <cmath>
#include <functional>

#include <gtest/gtest.h>

namespace vio {
namespace {

constexpr double kFps = 50.0;
const Vec3 kUp = Vec3(0.2, -0.1, 1.0).normalized();

// Frames in which the robot is tilted by a rotation in its own axes
void Feed(LevelCalibrator* c, double from, double to, bool at_rest,
          const std::function<Vec3(double)>& tilt, double sigma = 0.01) {
  for (double t = from; t < to; t += 1.0 / kFps) {
    c->Add(static_cast<int64_t>(t * 1e9), ExpSO3(tilt(t)) * kUp, sigma,
           at_rest);
  }
}

Vec3 Level(double) { return Vec3::Zero(); }

// Rocks by 1.5 deg about level
Vec3 Rock(double t) {
  return Vec3(0.026 * std::sin(1.7 * t), 0.026 * std::sin(2.3 * t), 0.0);
}

double Off(const LevelCalibration& c) { return (c.up - kUp).norm(); }

TEST(LevelCalibrationTest, LearnsFromStandingStill) {
  LevelCalibrator c;
  EXPECT_FALSE(c.Solve().ok);
  Feed(&c, 0.0, 2.5, true, Level);
  EXPECT_FALSE(c.Solve().ok);
  EXPECT_FALSE(c.Solve().problem.empty());
  EXPECT_NEAR(c.progress(), 0.83, 0.02);
  Feed(&c, 2.5, 3.1, true, Level);
  EXPECT_TRUE(c.Solve().ok);
  EXPECT_TRUE(c.Solve().at_rest);
  EXPECT_LT(Off(c.Solve()), 1e-9);
  EXPECT_EQ(c.progress(), 1.0);
  // It stays, also when the robot is then carried off
  Feed(&c, 3.1, 30.0, false, [](double) { return Vec3(0.5, 0.0, 0.0); });
  EXPECT_TRUE(c.Solve().at_rest);
  EXPECT_LT(Off(c.Solve()), 1e-9);
}

TEST(LevelCalibrationTest, LearnsFromDriving) {
  LevelCalibrator c;
  Feed(&c, 0.0, 19.0, false, Rock);
  EXPECT_FALSE(c.Solve().ok);
  Feed(&c, 19.0, 21.0, false, Rock);
  const LevelCalibration r = c.Solve();
  EXPECT_TRUE(r.ok);
  EXPECT_FALSE(r.at_rest);
  EXPECT_LT(Off(r), 0.005);
  EXPECT_NEAR(r.spread, 0.026, 0.004);
  // Standing still is the surer way, and replaces it
  Feed(&c, 21.0, 24.2, true, Level);
  EXPECT_TRUE(c.Solve().at_rest);
}

TEST(LevelCalibrationTest, RefusesACarriedRobot) {
  LevelCalibrator c;
  Feed(&c, 0.0, 30.0, false,
       [](double t) { return Vec3(0.3 * std::sin(t), 0.0, 0.0); });
  EXPECT_FALSE(c.Solve().ok);
  EXPECT_NE(c.Solve().problem.find("tilts too much"), std::string::npos);
  // Put down, it is forgotten
  Feed(&c, 30.0, 51.0, false, Rock);
  EXPECT_TRUE(c.Solve().ok);
}

TEST(LevelCalibrationTest, WaitsForTheTiltAndForFrames) {
  LevelCalibrator c;
  Feed(&c, 0.0, 30.0, true, Level, 0.05);
  EXPECT_FALSE(c.Solve().ok);
  Feed(&c, 30.0, 32.0, true, Level);
  // The images stopped for a while: what it did then is unknown
  Feed(&c, 34.0, 36.0, true, Level);
  EXPECT_FALSE(c.Solve().ok);
  Feed(&c, 36.0, 37.1, true, Level);
  EXPECT_TRUE(c.Solve().ok);
}

}  // namespace
}  // namespace vio
