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

// vioReplay: run the VO (mode a) or VIO (mode b) over a dataset in the
// EuRoC layout (devTools/datasets/FORMAT.md), write the trajectory in TUM
// format, and print ATE / RPE against the ground truth.

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

#include "vio/replay/Kitti.h"
#include "vio/replay/Replay.h"

namespace {

void Usage() {
  std::fprintf(
      stderr,
      "usage: vioReplay <EuRoC dataset or KITTI sequence dir> [options]\n"
      "  --mode vo|vio        fusion mode a (VO only, default) or b (VIO)\n"
      "  --imu-preset NAME    IMU noise for vio when imu0/sensor.yaml has\n"
      "                       none (see vio-core/imu-presets.json)\n"
      "  --presets PATH       imu-presets.json (default: the VIO_PRESETS\n"
      "                       environment variable)\n"
      "  --config PATH        a StereoConfig JSON: only its \"vo\" block\n"
      "                       is used, the camera comes from the dataset\n"
      "  --ba                 sliding-window bundle adjustment (needs GTSAM)\n"
      "  --trace PATH         per-frame CSV of the filter (mode vio)\n"
      "  --imu-noise-scale K  multiply the IMU noise densities by K "
      "(vibration;\n"
      "                       default 1)\n"
      "  --degrade-imu NAME   mode b on what preset NAME would have read\n"
      "                       (from the real IMU; the filter gets NAME's "
      "noise)\n"
      "  --degrade-seed N     seed for the device's errors (default 1)\n"
      "  --mount-error-deg D  IMU mount error the filter is not told about\n"
      "  --vibration NAME     with --degrade-imu: none or swerve (FRC logs)\n"
      "  --out PATH           trajectory, TUM format (default: none)\n"
      "  --max-frames N       stop after N frames\n"
      "  --no-gt-start        do not start at the ground-truth pose\n");
}

void PrintResult(const vio::ReplayResult& r,
                 const vio::ReplayOptions& options) {
  std::printf(
      "frames %d, PnP failures %d, rejected updates %d, %.1f ms/frame\n",
      r.frames, r.pnp_failures, r.rejected_updates, r.mean_frame_ms);
  if (options.mode == vio::ReplayOptions::Mode::kVio) {
    std::printf("ESKF %d recoveries, %d stationary updates\n", r.recoveries,
                r.stationary_updates);
  }
  if (options.vo.bundle_adjustment) {
    std::printf(
        "BA   %.1f ms/frame, %d window restarts; per frame %.0f stereo "
        "factors, %.1f new landmarks, %.1f retired\n",
        r.mean_ba_ms, r.ba_restarts, r.mean_stereo_factors,
        r.mean_new_landmarks, r.mean_retired_landmarks);
  }
  if (r.has_ground_truth) {
    std::printf(
        "ATE  rmse %.4f m, mean %.4f, median %.4f, max %.4f (%d poses)\n",
        r.ate.rmse, r.ate.mean, r.ate.median, r.ate.max, r.ate.count);
    std::printf("RPE  1 s: %.4f m rmse, %.3f deg rmse, drift %.2f %%\n",
                r.rpe.translation.rmse, r.rpe.rotation.rmse * 57.29578,
                r.rpe.drift_percent);
  }
  if (r.has_kitti) {
    std::printf(
        "KITTI drift (100-800 m): %.2f %%, %.2f deg/100 m (%d segments)\n",
        r.kitti.translation_percent, r.kitti.rotation_deg_per_100m,
        r.kitti.segments);
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    Usage();
    return 2;
  }
  std::string dataset_dir, out_path;
  bool bundle_adjustment = false;
  vio::ReplayOptions options;
  if (const char* env = std::getenv("VIO_PRESETS")) options.presets_path = env;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--mode") {
      const std::string m = next();
      if (m == "vo") {
        options.mode = vio::ReplayOptions::Mode::kVo;
      } else if (m == "vio") {
        options.mode = vio::ReplayOptions::Mode::kVio;
      } else {
        std::fprintf(stderr, "unknown mode %s\n", m.c_str());
        return 2;
      }
    } else if (a == "--imu-preset") {
      options.imu_preset = next();
    } else if (a == "--presets") {
      options.presets_path = next();
    } else if (a == "--config") {
      // Only the "vo" block matters: the camera comes from the dataset
      options.vo = vio::StereoConfig::Load(next()).vo;
    } else if (a == "--trace") {
      options.trace_path = next();
    } else if (a == "--ba") {
      bundle_adjustment = true;
    } else if (a == "--imu-noise-scale") {
      options.imu_noise_scale = std::atof(next().c_str());
    } else if (a == "--degrade-imu") {
      options.degrade_imu = next();
    } else if (a == "--degrade-seed") {
      options.degrade_seed = std::strtoull(next().c_str(), nullptr, 10);
    } else if (a == "--vibration") {
      options.vibration = next();
    } else if (a == "--mount-error-deg") {
      options.mount_error_deg = std::atof(next().c_str());
    } else if (a == "--out") {
      out_path = next();
    } else if (a == "--max-frames") {
      options.max_frames = std::atoi(next().c_str());
    } else if (a == "--no-gt-start") {
      options.start_at_ground_truth = false;
    } else if (a == "-h" || a == "--help") {
      Usage();
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      std::fprintf(stderr, "unknown option %s\n", a.c_str());
      Usage();
      return 2;
    } else {
      dataset_dir = a;
    }
  }
  // After the loop: --config replaces the whole vo block
  if (bundle_adjustment) options.vo.bundle_adjustment = true;
  try {
    if (vio::KittiSequence::IsKitti(dataset_dir)) {
      const auto sequence = vio::KittiSequence::Load(dataset_dir);
      options.progress = [](int k, int n) {
        if (k % 100 == 0 || k == n) std::fprintf(stderr, "\rframe %d/%d", k, n);
      };
      const vio::ReplayResult r = vio::RunKittiReplay(sequence, options);
      std::fprintf(stderr, "\n");
      if (!out_path.empty()) vio::WriteTum(out_path, r.trajectory);
      PrintResult(r, options);
      return 0;
    }
    const vio::EurocDataset dataset(dataset_dir);
    options.progress = [](int k, int n) {
      if (k % 100 == 0 || k == n) std::fprintf(stderr, "\rframe %d/%d", k, n);
    };
    const vio::ReplayResult r = vio::RunReplay(dataset, options);
    std::fprintf(stderr, "\n");
    if (!out_path.empty()) vio::WriteTum(out_path, r.trajectory);
    PrintResult(r, options);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "vioReplay: %s\n", e.what());
    return 1;
  }
  return 0;
}
