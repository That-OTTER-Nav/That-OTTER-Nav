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

#include "vio/imu/Imu.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace vio {
namespace {

constexpr double kPi = 3.14159265358979323846;
const std::string kPresets = std::string(VIO_CORE_DIR) + "/imu-presets.json";

TEST(ImuPresetTest, LoadsEveryPresetWithProvenance) {
  const std::vector<ImuPreset> presets = ImuPreset::LoadAll(kPresets);
  std::set<std::string> names;
  for (const auto& p : presets) names.insert(p.name);
  for (const char* name :
       {"systemcore", "pigeon2", "pigeon3", "pigeon1", "navx-mxp", "navx2-mxp",
        "navx3", "canandgyro", "adxrs450", "adis16448", "adis16470", "pinpoint",
        "ideal"}) {
    EXPECT_EQ(names.count(name), 1u) << name;
  }
  EXPECT_EQ(names.size(), presets.size()) << "duplicate preset names";
}

TEST(ImuPresetTest, SystemCoreMatchesItsSpecSheet) {
  const ImuPreset p = ImuPreset::Load(kPresets, "systemcore");
  EXPECT_DOUBLE_EQ(p.model.rate_hz, 400.0);
  EXPECT_TRUE(p.outputs.raw_gyro);
  EXPECT_TRUE(p.outputs.raw_accel);
  EXPECT_TRUE(p.outputs.fused_yaw);
  EXPECT_TRUE(p.outputs.fused_quaternion);
  EXPECT_TRUE(p.outputs.timestamped);
  // Within the published full-scale ranges
  EXPECT_LE(p.model.gyro_range, 4000.0 * kPi / 180.0 + 1e-6);
  EXPECT_GE(p.model.gyro_range, 125.0 * kPi / 180.0);
  EXPECT_LE(p.model.accel_range, 32.0 * kGravity + 1e-6);
  EXPECT_GE(p.model.accel_range, 4.0 * kGravity - 1e-6);
  // ST LSM6DSV32X datasheet, Table 3: 2.8 mdps/sqrt(Hz), 80 ug/sqrt(Hz),
  // 70 mdps/LSB at +/-2000 dps
  EXPECT_NEAR(p.model.gyro_noise_density, 2.8e-3 * kPi / 180.0, 1e-7);
  EXPECT_NEAR(p.model.accel_noise_density, 80e-6 * kGravity, 1e-6);
  EXPECT_NEAR(p.model.gyro_lsb, 70e-3 * kPi / 180.0, 1e-6);
}

TEST(ImuPresetTest, HeadingOnlyDevicesHaveNoRawOutputs) {
  const ImuPreset pinpoint = ImuPreset::Load(kPresets, "pinpoint");
  EXPECT_FALSE(pinpoint.outputs.raw_gyro);
  EXPECT_TRUE(pinpoint.outputs.fused_yaw);
  const ImuPreset adxrs = ImuPreset::Load(kPresets, "adxrs450");
  EXPECT_TRUE(adxrs.outputs.gyro_z_only);
  EXPECT_FALSE(adxrs.outputs.raw_accel);
}

// A still 200 Hz source, quieter than any preset, degraded to a Pigeon 2 that
// sends at 100 Hz: the device's rate, its noise, and the mount error.
TEST(ImuDegraderTest, TurnsAQuietSourceIntoThePreset) {
  ImuPreset pigeon = ImuPreset::Load(kPresets, "pigeon2");
  pigeon.model.rate_hz = 100.0;
  ImuDegrader::Source src;
  src.rate_hz = 200.0;
  src.gyro_noise_density = 2e-5;
  src.accel_noise_density = 1e-4;
  Rng rng(3);
  std::vector<ImuSample> still;
  for (int i = 0; i < 200 * 120; ++i) {
    ImuSample s;
    s.timestamp_ns = 1'000'000'000LL + i * 5'000'000LL;
    s.has_gyro = s.has_accel = true;
    s.gyro = src.gyro_noise_density * std::sqrt(200.0) * rng.Normal3();
    s.accel = Vec3(0.0, 0.0, 9.81) +
              src.accel_noise_density * std::sqrt(200.0) * rng.Normal3();
    still.push_back(s);
  }
  ImuDegrader d(pigeon, src, 7, 5.0 * std::numbers::pi / 180.0);
  const std::vector<ImuSample> out = d.Degrade(still);
  EXPECT_DOUBLE_EQ(d.rateHz(), 100.0);
  ASSERT_NEAR(static_cast<double>(out.size()), 100.0 * 120, 2.0);
  EXPECT_NEAR(static_cast<double>(out[1].timestamp_ns - out[0].timestamp_ns),
              1e7, 1.0);

  Vec3 g_mean = Vec3::Zero(), a_mean = Vec3::Zero();
  for (const auto& s : out) {
    g_mean += s.gyro;
    a_mean += s.accel;
  }
  g_mean /= out.size();
  a_mean /= out.size();
  double g_var = 0.0;
  for (const auto& s : out) g_var += (s.gyro - g_mean).squaredNorm();
  g_var /= 3.0 * out.size();
  // Per-sample sigma at 100 Hz: the preset's density (the source adds a
  // little), plus quantization
  const double expected =
      std::sqrt(pigeon.model.gyro_noise_density *
                    pigeon.model.gyro_noise_density * 100.0 +
                pigeon.model.gyro_lsb * pigeon.model.gyro_lsb / 12.0);
  EXPECT_NEAR(std::sqrt(g_var), expected, 0.1 * expected);
  // A 5 degree mount error, about a random axis, and gravity turned by it
  // (to within the accelerometer's scale errors)
  constexpr double kDeg = 180.0 / std::numbers::pi;
  EXPECT_NEAR(LogSO3(d.mount()).norm() * kDeg, 5.0, 1e-9);
  const Vec3 expected_down = d.mount() * Vec3::UnitZ();
  EXPECT_LT(
      std::acos(std::min(1.0, a_mean.normalized().dot(expected_down))) * kDeg,
      0.3);

  // A device faster than the source keeps the source's rate
  pigeon.model.rate_hz = 400.0;
  EXPECT_DOUBLE_EQ(ImuDegrader(pigeon, src, 7, 0.0).rateHz(), 200.0);
}

// Measured swerve vibration: its RMS per axis while driving, level in the
// world whatever the body's attitude, and none at rest.
TEST(ImuDegraderTest, AddsDrivetrainVibrationWhileMoving) {
  ImuDegrader::Source src;
  std::vector<ImuSample> still;
  for (int i = 0; i < 200 * 60; ++i) {
    ImuSample s;
    s.timestamp_ns = i * 5'000'000LL;
    s.has_gyro = s.has_accel = true;
    s.accel = Vec3(0.0, 0.0, 9.81);
    still.push_back(s);
  }
  ImuDegrader::Vibration v = ImuDegrader::Vibration::Swerve();
  v.robot_log_sd = 0.0;
  const Mat3 R = ExpSO3(Vec3(0.0, 0.0, 0.7));  // yawed: x, y mix, z stays
  auto run = [&](double speed) {
    ImuDegrader d(ImuPreset::Load(kPresets, "systemcore"), src, 4);
    d.SetVibration(v);
    const auto out = d.Degrade(still, [&](int64_t, Mat3* r, double* sp) {
      *r = R;
      *sp = speed;
      return true;
    });
    Vec3 mean = Vec3::Zero(), var = Vec3::Zero();
    for (const auto& s : out) mean += s.accel;
    mean /= out.size();
    for (const auto& s : out) var += (s.accel - mean).cwiseAbs2();
    return Vec3((var / out.size()).cwiseSqrt());
  };
  const Vec3 moving = run(1.0);
  EXPECT_NEAR(std::hypot(moving.x(), moving.y()), std::hypot(3.1, 3.1), 0.4);
  EXPECT_NEAR(moving.z(), 6.4, 0.6);
  EXPECT_LT(run(0.0).maxCoeff(), 0.05);
  EXPECT_NEAR(v.Rms(), std::sqrt((2 * 3.1 * 3.1 + 6.4 * 6.4) / 3), 1e-12);
}

TEST(ImuDegraderTest, KeepsTheSourceRateAndRefusesGyroOnlyDevices) {
  ImuDegrader::Source src;
  src.rate_hz = 200.0;
  EXPECT_DOUBLE_EQ(
      ImuDegrader(ImuPreset::Load(kPresets, "systemcore"), src, 1).rateHz(),
      200.0);
  // Noisier source than the device: nothing to add
  src.gyro_noise_density = 1.0;
  EXPECT_EQ(ImuDegrader(ImuPreset::Load(kPresets, "systemcore"), src, 1)
                .excess()
                .model.gyro_noise_density,
            0.0);
  EXPECT_THROW(ImuDegrader(ImuPreset::Load(kPresets, "adxrs450"), src, 1),
               std::invalid_argument);
}

TEST(ImuPresetTest, RejectsAMissingPreset) {
  EXPECT_THROW(ImuPreset::Load(kPresets, "no-such-imu"), std::runtime_error);
  EXPECT_THROW(ImuPreset::LoadAll("no-such-file.json"), std::runtime_error);
}

TEST(RngTest, IsTheSameOnEveryPlatform) {
  // splitmix64's published first output for seed 0
  Rng rng(0);
  EXPECT_EQ(rng.NextU64(), 0xE220A8397B1DCDAFull);
  Rng a(42), b(42);
  for (int i = 0; i < 100; ++i) EXPECT_EQ(a.Normal(), b.Normal());
}

TEST(RngTest, NormalHasUnitVariance) {
  Rng rng(7);
  constexpr int n = 200000;
  double sum = 0.0, sum2 = 0.0;
  for (int i = 0; i < n; ++i) {
    const double x = rng.Normal();
    sum += x;
    sum2 += x * x;
  }
  EXPECT_NEAR(sum / n, 0.0, 0.01);
  EXPECT_NEAR(sum2 / n, 1.0, 0.01);
}

TEST(ImuSimulatorTest, IdealDeviceReportsTheTruth) {
  ImuSimulator sim(ImuPreset::Load(kPresets, "ideal"), 1);
  const Vec3 w(0.1, -0.2, 0.3), a(0.5, 0.0, kGravity);
  const ImuSample s = sim.Sample(5'000'000, w, a, 0.7);
  EXPECT_TRUE((s.gyro - w).norm() < 1e-12);
  EXPECT_TRUE((s.accel - a).norm() < 1e-12);
  EXPECT_NEAR(s.yaw, 0.7, 1e-12);
  EXPECT_EQ(s.timestamp_ns, 5'000'000);
}

TEST(ImuSimulatorTest, WhiteNoiseMatchesTheDensity) {
  ImuPreset p = ImuPreset::Load(kPresets, "systemcore");
  p.model.gyro_bias_random_walk = 0.0;
  p.model.accel_bias_random_walk = 0.0;
  p.model.gyro_lsb = p.model.accel_lsb = 0.0;
  ImuSimulator sim(p, 3);
  constexpr int n = 40000;
  const int64_t step = static_cast<int64_t>(1e9 / p.model.rate_hz);
  Vec3 sum = Vec3::Zero(), sum2 = Vec3::Zero();
  for (int i = 0; i < n; ++i) {
    const ImuSample s =
        sim.Sample(i * step, Vec3::Zero(), Vec3(0, 0, kGravity), 0.0);
    const Vec3 e = s.gyro - sim.gyroBias();
    sum += e;
    sum2 += e.cwiseProduct(e);
  }
  const double expected =
      p.model.gyro_noise_density * std::sqrt(p.model.rate_hz);
  for (int i = 0; i < 3; ++i) {
    const double sigma = std::sqrt(sum2[i] / n - std::pow(sum[i] / n, 2));
    EXPECT_NEAR(sigma / expected, 1.0, 0.03) << "axis " << i;
  }
}

TEST(ImuSimulatorTest, SaturatesAndQuantizes) {
  const ImuPreset p = ImuPreset::Load(kPresets, "adxrs450");
  ImuSimulator sim(p, 5);
  const ImuSample s = sim.Sample(0, Vec3(1.0, 1.0, 50.0), Vec3::Zero(), 0.0);
  EXPECT_FALSE(s.has_accel);
  EXPECT_EQ(s.gyro.x(), 0.0);  // single-axis part
  EXPECT_EQ(s.gyro.y(), 0.0);
  EXPECT_NEAR(s.gyro.z(), p.model.gyro_range, p.model.gyro_lsb);
  const double steps = s.gyro.z() / p.model.gyro_lsb;
  EXPECT_NEAR(steps, std::round(steps), 1e-6);
}

TEST(ImuSimulatorTest, FusedYawDriftsAtThePresetRate) {
  const ImuPreset p = ImuPreset::Load(kPresets, "pigeon2");
  constexpr int seeds = 400;
  constexpr double seconds = 60.0;
  double sum2 = 0.0;
  for (int seed = 0; seed < seeds; ++seed) {
    ImuSimulator sim(p, seed);
    sim.Sample(0, Vec3::Zero(), Vec3(0, 0, kGravity), 0.0);
    const ImuSample s = sim.Sample(static_cast<int64_t>(seconds * 1e9),
                                   Vec3::Zero(), Vec3(0, 0, kGravity), 0.0);
    sum2 += s.yaw * s.yaw;
  }
  const double expected =
      std::hypot(p.model.yaw_drift * seconds, p.model.yaw_noise);
  EXPECT_NEAR(std::sqrt(sum2 / seeds) / expected, 1.0, 0.15);
}

TEST(ImuSimulatorTest, UntimestampedDevicesAreStampedOnArrival) {
  const ImuPreset p = ImuPreset::Load(kPresets, "pigeon1");
  ASSERT_FALSE(p.outputs.timestamped);
  ImuSimulator sim(p, 1);
  const ImuSample s = sim.Sample(1'000'000'000, Vec3::Zero(), Vec3::Zero(), 0);
  EXPECT_EQ(s.timestamp_ns,
            1'000'000'000 + static_cast<int64_t>(p.model.latency_s * 1e9));
}

// The same numbers are asserted by devTools/datasets/test_imu_models.py: a
// seed gives the same stream in C++ and Python
TEST(ImuSimulatorTest, MatchesThePythonTwin) {
  Rng rng(42);
  EXPECT_NEAR(rng.Normal(), 0.4147197504315306, 1e-15);
  EXPECT_NEAR(rng.Normal(), 0.6526812221519429, 1e-15);
  EXPECT_NEAR(rng.Normal(), -0.8918862136277563, 1e-15);

  ImuSimulator sim(ImuPreset::Load(kPresets, "systemcore"), 11);
  const double gyro[3][3] = {{0.1075096, -0.2040239, 0.0},
                             {0.1038445, -0.2015805, 0.2993165},
                             {0.1014011, -0.2028022, 0.598633}};
  const double accel[3][3] = {{0.540818, 0.210584, 9.806514},
                              {0.536032, 0.224942, 9.830444},
                              {0.540818, 0.19144, 9.820872}};
  const double yaw[3] = {-6.952671723681192e-06, 0.20014291765418246,
                         0.3997814401420432};
  for (int i = 0; i < 3; ++i) {
    const ImuSample s = sim.Sample(i * 2'500'000, Vec3(0.1, -0.2, 0.3 * i),
                                   Vec3(0.5, 0.1, kGravity), 0.2 * i);
    EXPECT_EQ(s.timestamp_ns, i * 2'500'000);
    for (int j = 0; j < 3; ++j) {
      EXPECT_NEAR(s.gyro[j], gyro[i][j], 1e-9) << i << "," << j;
      EXPECT_NEAR(s.accel[j], accel[i][j], 1e-9) << i << "," << j;
    }
    EXPECT_NEAR(s.yaw, yaw[i], 1e-12) << i;
  }
}

TEST(ImuSimulatorTest, SpecificForceReadsUpWhenStill) {
  const Vec3 f = SpecificForce(Mat3::Identity(), Vec3::Zero());
  EXPECT_NEAR(f.z(), kGravity, 1e-12);
}

}  // namespace
}  // namespace vio
