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

#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "SyntheticWorld.h"
#include "vio/frontend/DisparityCalibrator.h"
#include "vio/imu/Imu.h"

// The two parts that work on tracks, on made-up ones: the points of a room as
// a camera on a path sees them, with noise.
namespace vio {
namespace {

struct Tracks {
  test::StereoRig rig;
  std::vector<Vec3> points;
  std::mt19937 rng{7};

  Tracks() {
    // On the walls, and a few boxes in between
    std::uniform_real_distribution<double> a(-1.0, 1.0);
    for (int i = 0; i < 1500; ++i) {
      Vec3 p(4.0 * a(rng), 3.0 * a(rng), 1.5 + 1.5 * a(rng));
      if (i % 3 == 0) p.x() = std::copysign(4.0, p.x());
      if (i % 3 == 1) p.y() = std::copysign(3.0, p.y());
      points.push_back(p);
    }
  }

  std::vector<InertialWindow::Sighting> See(const Pose& T_world_body,
                                            double noise,
                                            const DisparityError& error) {
    std::normal_distribution<double> n(0.0, 1.0);
    const Pose T = (T_world_body * rig.BodyFromLeftOptical()).inverse();
    const StereoCamera& c = rig.camera;
    std::vector<InertialWindow::Sighting> out;
    for (size_t i = 0; i < points.size(); ++i) {
      const Vec3 q = T * points[i];
      if (q.z() < 0.3) continue;
      const double u = c.fx * q.x() / q.z() + c.cx;
      const double v = c.fy * q.y() / q.z() + c.cy;
      if (u < 0 || v < 0 || u >= c.width || v >= c.height) continue;
      out.push_back(
          {static_cast<int>(i), u + noise * n(rng), v + noise * n(rng),
           c.fx * c.baseline / q.z() + error.At(c, u) + noise * n(rng)});
    }
    return out;
  }
};

void Feed(DisparityCalibrator* calibrator,
          const std::vector<InertialWindow::Sighting>& seen, const Pose& cam) {
  Features f;
  std::vector<float> right_u;
  for (const auto& s : seen) {
    f.points.emplace_back(static_cast<float>(s.u), static_cast<float>(s.v));
    f.ids.push_back(s.id);
    right_u.push_back(static_cast<float>(s.u - s.d));
  }
  calibrator->Update(f, right_u, cam, false);
}

TEST(DisparityCalibratorTest, FindsTheErrorFromMotion) {
  for (const DisparityError truth :
       {DisparityError{-0.6, 0.5}, {}, {0.5, 0.4}}) {
    Tracks tracks;
    DisparityCalibrator calibrator(tracks.rig.camera);
    const test::Path path;
    for (int k = 0; k < 400; ++k) {
      const Pose T = path.At(k / 30.0);
      Feed(&calibrator, tracks.See(T, 0.2, truth),
           T * tracks.rig.BodyFromLeftOptical());
    }
    EXPECT_GT(calibrator.pairs(), 10);
    EXPECT_NEAR(calibrator.error().offset, truth.offset, 0.1);
    EXPECT_NEAR(calibrator.error().slope, truth.slope, 0.1);
  }
}

TEST(DisparityCalibratorTest, SaysNothingAtRest) {
  Tracks tracks;
  DisparityCalibrator calibrator(tracks.rig.camera);
  const Pose T = test::Path{}.At(1.0);
  for (int k = 0; k < 200; ++k) {
    Feed(&calibrator, tracks.See(T, 0.2, {0.5, -0.3}),
         T * tracks.rig.BodyFromLeftOptical());
  }
  EXPECT_EQ(calibrator.pairs(), 0);
  EXPECT_EQ(calibrator.error().offset, 0.0);
  EXPECT_EQ(calibrator.error().slope, 0.0);
}

TEST(DisparityCalibratorTest, StartsFromWhatIsKnownAndCorrectsIt) {
  Tracks tracks;
  DisparityCalibrator::Options options;
  options.prior = {0.3, -0.1};
  options.prior_sigma = {0.2, 0.2};
  DisparityCalibrator calibrator(tracks.rig.camera, options);
  EXPECT_EQ(calibrator.error().offset, 0.3);
  EXPECT_EQ(calibrator.error().slope, -0.1);
  const test::Path path;
  for (int k = 0; k < 400; ++k) {
    const Pose T = path.At(k / 30.0);
    Feed(&calibrator, tracks.See(T, 0.2, {0.5, -0.3}),
         T * tracks.rig.BodyFromLeftOptical());
  }
  EXPECT_NEAR(calibrator.error().offset, 0.5, 0.1);
  EXPECT_NEAR(calibrator.error().slope, -0.3, 0.1);
}

constexpr double kImuRate = 200.0;

std::vector<Preintegration::Step> ImuSteps(const test::Path& path, double t0,
                                           double t1, const Vec3& bg,
                                           const Vec3& ba) {
  std::vector<Preintegration::Step> out;
  const int n = static_cast<int>(std::lround((t1 - t0) * kImuRate));
  const double h = (t1 - t0) / n;
  for (int i = 0; i < n; ++i) {
    const double t = t0 + (i + 0.5) * h;
    out.push_back({path.AngularVelocityBody(t) + bg,
                   path.At(t).linear().transpose() *
                           (path.AccelerationWorld(t) + Vec3(0, 0, kGravity)) +
                       ba,
                   h});
  }
  return out;
}

TEST(PreintegrationTest, FollowsTheMotionAndTheBiases) {
  const test::Path path;
  Preintegration m;
  m.steps = ImuSteps(path, 1.0, 1.5, Vec3::Zero(), Vec3::Zero());
  m.Integrate(Vec3::Zero(), Vec3::Zero(), {});
  const Pose a = path.At(1.0), b = path.At(1.5);
  constexpr double h = 1e-4;
  const Vec3 v0 =
      (path.At(1.0 + h).translation() - path.At(1.0 - h).translation()) /
      (2 * h);
  const Vec3 g(0, 0, -kGravity);
  EXPECT_LT(LogSO3((a.linear() * m.R).transpose() * b.linear()).norm(), 1e-4);
  EXPECT_LT((a.translation() + v0 * m.dt + 0.5 * g * m.dt * m.dt +
             a.linear() * m.p - b.translation())
                .norm(),
            1e-3);
  // Moving the biases a little against the derivatives' word for it
  const Vec3 dbg(1e-3, -2e-3, 1.5e-3), dba(0.02, -0.01, 0.03);
  Preintegration moved = m;
  moved.Integrate(dbg, dba, {});
  EXPECT_LT(LogSO3((m.R * ExpSO3(m.R_bg * dbg)).transpose() * moved.R).norm(),
            2e-6);
  EXPECT_LT((m.v + m.v_bg * dbg + m.v_ba * dba - moved.v).norm(), 2e-5);
  EXPECT_LT((m.p + m.p_bg * dbg + m.p_ba * dba - moved.p).norm(), 1e-5);
}

TEST(InertialWindowTest, FollowsARobotAndFindsTheBiases) {
  Tracks tracks;
  const test::Path path;
  const Vec3 bg(0.01, -0.008, 0.012), ba(0.1, -0.08, 0.05);
  Preintegration::Noise noise;
  InertialWindow window(tracks.rig.camera, tracks.rig.BodyFromLeftOptical(), {},
                        noise, 1e-5, 1e-4);
  constexpr double kFrame = 1.0 / 30.0;
  const DisparityError disparity{0.4, -0.2};
  InertialWindow::State s;
  s.R = path.At(0.0).linear();
  s.p = path.At(0.0).translation();
  s.v = (path.At(1e-4).translation() - s.p) / 1e-4;
  window.Start(s, {0.01, 0.1, 0.02, 0.2},
               tracks.See(path.At(0.0), 0.3, disparity));
  Pose T = path.At(0.0);
  int lost = 0;
  for (int k = 1; k < 450; ++k) {
    const double t = k * kFrame;
    auto seen = tracks.See(path.At(t), 0.3, disparity);
    // Some without a match, some wrong
    for (size_t i = 0; i < seen.size(); ++i) {
      if (i % 5 == 0) seen[i].d = std::numeric_limits<double>::quiet_NaN();
      if (i % 40 == static_cast<size_t>(k) % 40) seen[i].u += 15.0;
    }
    const auto motion =
        window.Add(ImuSteps(path, t - kFrame, t, bg, ba), seen, disparity);
    ASSERT_TRUE(motion) << "stopped at " << t;
    if (motion->points < 10) ++lost;
    T = Rigid(T * motion->T_prev_curr);
    ASSERT_LE(window.size(), 16u);
  }
  EXPECT_EQ(lost, 0);
  EXPECT_LT((T.translation() - path.At(449 * kFrame).translation()).norm(),
            0.05);
  EXPECT_LT((window.state().bg - bg).norm(), 2e-3);
  EXPECT_LT((window.state().ba - ba).norm(), 0.05);
}

}  // namespace
}  // namespace vio
