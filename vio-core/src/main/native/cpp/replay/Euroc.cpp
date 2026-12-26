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

#include "vio/replay/Euroc.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <wpi/json.h>

namespace stdfs = std::filesystem;

namespace vio {

namespace {

std::string Trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r\n");
  if (a == std::string::npos) return "";
  const auto b = s.find_last_not_of(" \t\r\n");
  return s.substr(a, b - a + 1);
}

std::string Unquote(std::string s) {
  s = Trim(s);
  if (s.size() >= 2 && (s.front() == '"' || s.front() == '\'') &&
      s.back() == s.front()) {
    return s.substr(1, s.size() - 2);
  }
  return s;
}

std::vector<double> ParseList(const std::string& text) {
  // "[1, 2, 3]" possibly spread over lines
  const auto a = text.find('['), b = text.rfind(']');
  if (a == std::string::npos || b == std::string::npos || b < a) {
    throw std::runtime_error("expected a [list]: " + text);
  }
  std::vector<double> out;
  std::stringstream ss(text.substr(a + 1, b - a - 1));
  std::string item;
  while (std::getline(ss, item, ',')) {
    item = Trim(item);
    if (item.empty()) continue;
    out.push_back(std::stod(item));
  }
  return out;
}

// Flat "key: value" pairs. A value with an unclosed '[' continues over the
// following lines; an indented block under a key ("T_BS:\n  rows: 4\n
// data: [...]") is collected under "T_BS.rows", "T_BS.data".
std::map<std::string, std::string> ParseYaml(std::istream& in) {
  std::map<std::string, std::string> out;
  std::string line, parent, pending_key, pending_value;
  int depth = 0;
  while (std::getline(in, line)) {
    const auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    if (!pending_key.empty()) {
      pending_value += " " + line;
      depth += static_cast<int>(std::count(line.begin(), line.end(), '[')) -
               static_cast<int>(std::count(line.begin(), line.end(), ']'));
      if (depth <= 0) {
        out[pending_key] = pending_value;
        pending_key.clear();
      }
      continue;
    }
    if (Trim(line).empty() || Trim(line).rfind("%YAML", 0) == 0 ||
        Trim(line) == "---") {
      continue;
    }
    const bool indented = line[0] == ' ' || line[0] == '\t';
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    std::string key = Trim(line.substr(0, colon));
    std::string value = Trim(line.substr(colon + 1));
    if (!indented) parent.clear();
    if (indented && !parent.empty()) key = parent + "." + key;
    if (value.empty() || value.rfind("!!", 0) == 0) {
      if (!indented) parent = key;
      continue;
    }
    depth = static_cast<int>(std::count(value.begin(), value.end(), '[')) -
            static_cast<int>(std::count(value.begin(), value.end(), ']'));
    if (depth > 0) {
      pending_key = key;
      pending_value = value;
    } else {
      out[key] = value;
    }
  }
  if (!pending_key.empty()) {
    throw std::runtime_error("unclosed list for " + pending_key);
  }
  return out;
}

std::vector<std::vector<std::string>> ReadCsv(const stdfs::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path.string());
  std::vector<std::vector<std::string>> rows;
  std::string line;
  while (std::getline(in, line)) {
    line = Trim(line);
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> cells;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) cells.push_back(Trim(cell));
    rows.push_back(std::move(cells));
  }
  return rows;
}

std::map<int64_t, std::string> ReadImageList(const stdfs::path& dir) {
  std::map<int64_t, std::string> out;
  for (const auto& row : ReadCsv(dir / "data.csv")) {
    if (row.size() < 2) continue;
    const stdfs::path image = dir / "data" / row[1];
    // The last ones of a recording that ended with the power
    std::error_code missing;
    if (stdfs::file_size(image, missing) == 0) continue;
    out[std::stoll(row[0])] = image.string();
  }
  return out;
}

void WriteMatrix(std::ostream& out, const Pose& T) {
  out << "T_BS:\n  cols: 4\n  rows: 4\n  data: [";
  const Eigen::Matrix4d M = T.matrix();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      char buf[40];
      std::snprintf(buf, sizeof(buf), "%.17g", M(r, c));
      out << buf
          << (r == 3 && c == 3 ? "]\n" : (c == 3 ? ",\n         " : ", "));
    }
  }
}

std::string List(const std::vector<double>& v) {
  std::string s = "[";
  for (size_t i = 0; i < v.size(); ++i) {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%.17g", v[i]);
    s += buf;
    if (i + 1 < v.size()) s += ", ";
  }
  return s + "]";
}

}  // namespace

EurocSensor EurocSensor::Load(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  EurocSensor s;
  try {
    const auto y = ParseYaml(in);
    auto get = [&y](const std::string& k) -> const std::string* {
      const auto it = y.find(k);
      return it == y.end() ? nullptr : &it->second;
    };
    if (auto v = get("sensor_type")) s.sensor_type = Unquote(*v);
    if (auto v = get("rate_hz")) s.rate_hz = std::stod(*v);
    if (auto v = get("camera_model")) s.camera_model = Unquote(*v);
    if (auto v = get("intrinsics")) s.intrinsics = ParseList(*v);
    if (auto v = get("distortion_model")) s.distortion_model = Unquote(*v);
    if (auto v = get("distortion_coefficients")) {
      s.distortion_coefficients = ParseList(*v);
    }
    // FORMAT.md's extra radial terms, appended in OpenCV's order: k1, k2, p1,
    // p2, k3 (5 coefficients), then k4, k5, k6 (8, the rational model)
    if (s.distortion_model == "radial-tangential" &&
        s.distortion_coefficients.size() == 4) {
      const auto* k3 = get("distortion_k3");
      const auto* rational = get("distortion_rational");
      if (k3 || rational) {
        s.distortion_coefficients.push_back(k3 ? std::stod(*k3) : 0.0);
      }
      if (rational) {
        const auto k = ParseList(*rational);
        if (k.size() != 3) {
          throw std::runtime_error("distortion_rational needs [k4, k5, k6]");
        }
        s.distortion_coefficients.insert(s.distortion_coefficients.end(),
                                         k.begin(), k.end());
      }
    }
    if (auto v = get("resolution")) {
      const auto r = ParseList(*v);
      if (r.size() != 2) throw std::runtime_error("resolution needs [w, h]");
      s.width = static_cast<int>(r[0]);
      s.height = static_cast<int>(r[1]);
    }
    if (auto v = get("gyroscope_noise_density")) {
      s.gyroscope_noise_density = std::stod(*v);
    }
    if (auto v = get("gyroscope_random_walk")) {
      s.gyroscope_random_walk = std::stod(*v);
    }
    if (auto v = get("accelerometer_noise_density")) {
      s.accelerometer_noise_density = std::stod(*v);
    }
    if (auto v = get("accelerometer_random_walk")) {
      s.accelerometer_random_walk = std::stod(*v);
    }
    if (auto v = get("T_BS.data")) {
      const auto d = ParseList(*v);
      if (d.size() != 16) throw std::runtime_error("T_BS needs 16 values");
      Eigen::Matrix4d M;
      for (int i = 0; i < 16; ++i) M(i / 4, i % 4) = d[i];
      s.T_BS.matrix() = M;
      s.T_BS = Rigid(s.T_BS);
    }
  } catch (const std::exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  return s;
}

void EurocSensor::Save(const std::string& path) const {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot write " + path);
  out << "# Written by vio-core (EurocSensor::Save)\n";
  out << "sensor_type: " << sensor_type << "\n";
  WriteMatrix(out, T_BS);
  out << "rate_hz: " << rate_hz << "\n";
  if (sensor_type == "camera") {
    out << "resolution: [" << width << ", " << height << "]\n";
    out << "camera_model: " << camera_model << "\n";
    out << "intrinsics: " << List(intrinsics) << "\n";
    out << "distortion_model: " << distortion_model << "\n";
    out << "distortion_coefficients: " << List(distortion_coefficients) << "\n";
  } else {
    char buf[200];
    std::snprintf(buf, sizeof(buf),
                  "gyroscope_noise_density: %.9g\ngyroscope_random_walk: "
                  "%.9g\naccelerometer_noise_density: "
                  "%.9g\naccelerometer_random_walk: %.9g\n",
                  gyroscope_noise_density, gyroscope_random_walk,
                  accelerometer_noise_density, accelerometer_random_walk);
    out << buf;
  }
}

EurocDataset::EurocDataset(const std::string& root) : root_(root) {
  const stdfs::path mav = stdfs::path(root) / "mav0";
  cam0_ = EurocSensor::Load((mav / "cam0" / "sensor.yaml").string());
  cam1_ = EurocSensor::Load((mav / "cam1" / "sensor.yaml").string());
  const auto left = ReadImageList(mav / "cam0");
  const auto right = ReadImageList(mav / "cam1");
  for (const auto& [t, path] : left) {
    const auto it = right.find(t);
    if (it != right.end()) frames_.push_back({t, path, it->second});
  }
  if (stdfs::exists(mav / "imu0" / "data.csv")) {
    if (stdfs::exists(mav / "imu0" / "sensor.yaml")) {
      imu0_ = EurocSensor::Load((mav / "imu0" / "sensor.yaml").string());
    }
    for (const auto& row : ReadCsv(mav / "imu0" / "data.csv")) {
      if (row.size() < 7) continue;
      ImuSample s;
      s.timestamp_ns = std::stoll(row[0]);
      s.has_gyro = s.has_accel = true;
      s.gyro = Vec3(std::stod(row[1]), std::stod(row[2]), std::stod(row[3]));
      s.accel = Vec3(std::stod(row[4]), std::stod(row[5]), std::stod(row[6]));
      imu_.push_back(s);
    }
    std::sort(imu_.begin(), imu_.end(), [](const auto& a, const auto& b) {
      return a.timestamp_ns < b.timestamp_ns;
    });
  }
  const stdfs::path gt = mav / "state_groundtruth_estimate0" / "data.csv";
  if (stdfs::exists(gt)) {
    for (const auto& row : ReadCsv(gt)) {
      if (row.size() < 8) continue;
      GroundTruth g;
      g.timestamp_ns = std::stoll(row[0]);
      g.T_world_body.translation() =
          Vec3(std::stod(row[1]), std::stod(row[2]), std::stod(row[3]));
      const Eigen::Quaterniond q(std::stod(row[4]), std::stod(row[5]),
                                 std::stod(row[6]), std::stod(row[7]));
      g.T_world_body.linear() = q.normalized().toRotationMatrix();
      if (row.size() >= 11) {
        g.velocity =
            Vec3(std::stod(row[8]), std::stod(row[9]), std::stod(row[10]));
      }
      gt_.push_back(g);
    }
  }
  const stdfs::path meta = stdfs::path(root) / "photonvision.json";
  if (stdfs::exists(meta)) {
    std::ifstream in(meta);
    const auto j = wpi::json::parse(in);
    if (j.contains("imu_model") && j.at("imu_model").is_string()) {
      imu_model_ = j.at("imu_model").get<std::string>();
    }
  }
}

cv::Mat EurocDataset::Left(const StereoFrame& f) const {
  return cv::imread(f.left_path, cv::IMREAD_GRAYSCALE);
}

cv::Mat EurocDataset::Right(const StereoFrame& f) const {
  return cv::imread(f.right_path, cv::IMREAD_GRAYSCALE);
}

struct EurocWriter::Files {
  std::ofstream cam0, cam1, imu, gt;
};

EurocWriter::EurocWriter(const std::string& root, const EurocSensor& cam0,
                         const EurocSensor& cam1,
                         const std::optional<EurocSensor>& imu0,
                         const std::string& photonvision_json)
    : root_(root), files_(new Files) {
  const stdfs::path mav = stdfs::path(root) / "mav0";
  if (stdfs::exists(mav)) {
    delete files_;
    throw std::runtime_error(root + " already holds a dataset");
  }
  for (const char* cam : {"cam0", "cam1"}) {
    stdfs::create_directories(mav / cam / "data");
  }
  stdfs::create_directories(mav / "state_groundtruth_estimate0");
  cam0.Save((mav / "cam0" / "sensor.yaml").string());
  cam1.Save((mav / "cam1" / "sensor.yaml").string());
  files_->cam0.open(mav / "cam0" / "data.csv");
  files_->cam1.open(mav / "cam1" / "data.csv");
  files_->cam0 << "#timestamp [ns],filename\n";
  files_->cam1 << "#timestamp [ns],filename\n";
  if (imu0) {
    stdfs::create_directories(mav / "imu0");
    imu0->Save((mav / "imu0" / "sensor.yaml").string());
    files_->imu.open(mav / "imu0" / "data.csv");
    files_->imu << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad "
                   "s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m "
                   "s^-2],a_RS_S_z [m s^-2]\n";
  }
  files_->gt.open(mav / "state_groundtruth_estimate0" / "data.csv");
  files_->gt << "#timestamp [ns],p_RS_R_x [m],p_RS_R_y [m],p_RS_R_z [m],"
                "q_RS_w [],q_RS_x [],q_RS_y [],q_RS_z [],v_RS_R_x [m s^-1],"
                "v_RS_R_y [m s^-1],v_RS_R_z [m s^-1]\n";
  std::ofstream(stdfs::path(root) / "photonvision.json") << photonvision_json;
}

EurocWriter::~EurocWriter() { delete files_; }

void EurocWriter::AddFrame(int64_t t, const cv::Mat& left,
                           const cv::Mat& right) {
  const stdfs::path mav = stdfs::path(root_) / "mav0";
  const std::string name = std::to_string(t) + ".png";
  if (!cv::imwrite((mav / "cam0" / "data" / name).string(), left) ||
      !cv::imwrite((mav / "cam1" / "data" / name).string(), right)) {
    throw std::runtime_error("cannot write images under " + root_);
  }
  files_->cam0 << t << "," << name << "\n";
  files_->cam1 << t << "," << name << "\n";
}

void EurocWriter::AddImu(const ImuSample& s) {
  char buf[256];
  std::snprintf(buf, sizeof(buf),
                "%" PRId64 ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                s.timestamp_ns, s.gyro.x(), s.gyro.y(), s.gyro.z(), s.accel.x(),
                s.accel.y(), s.accel.z());
  files_->imu << buf;
}

void EurocWriter::AddGroundTruth(const GroundTruth& g) {
  const Eigen::Quaterniond q(g.T_world_body.linear());
  const Vec3 p = g.T_world_body.translation();
  const Vec3 v = g.velocity.value_or(Vec3::Zero());
  char buf[400];
  std::snprintf(
      buf, sizeof(buf),
      "%" PRId64
      ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
      g.timestamp_ns, p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z(), v.x(),
      v.y(), v.z());
  files_->gt << buf;
}

}  // namespace vio
