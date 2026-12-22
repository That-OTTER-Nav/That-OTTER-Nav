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

// Cross-language packet fixtures (see PacketFixtureTest.java): decode the
// Java-encoded bytes, compare every field exactly with the readable copy, then
// re-encode and require byte-identical output.

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <frc/geometry/Transform3d.h>
#include <wpi/json.h>

#include "gtest/gtest.h"
#include "photon/dataflow/structures/Packet.h"
#include "photon/targeting/PhotonPipelineResult.h"

namespace stdfs = std::filesystem;

namespace {
stdfs::path FixtureDir() {
  // Tests run from the native install folder; walk up to the repository.
  for (stdfs::path p = stdfs::current_path(); !p.empty(); p = p.parent_path()) {
    if (stdfs::is_directory(p / "test-resources")) {
      return p / "test-resources" / "golden" / "packets";
    }
    if (p == p.parent_path()) break;
  }
  return {};
}

wpi::json ReadJson(const stdfs::path& file) {
  std::ifstream in(file);
  std::stringstream ss;
  ss << in.rdbuf();
  return wpi::json::parse(ss.str());
}

std::vector<uint8_t> FromHex(const std::string& hex) {
  std::vector<uint8_t> out;
  out.reserve(hex.size() / 2);
  for (size_t i = 0; i + 1 < hex.size(); i += 2) {
    out.push_back(
        static_cast<uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
  }
  return out;
}

void ExpectTransform(const wpi::json& j, const frc::Transform3d& t,
                     const std::string& where) {
  auto q = t.Rotation().GetQuaternion();
  EXPECT_EQ(j.at("x").get<double>(), t.X().value()) << where << ".x";
  EXPECT_EQ(j.at("y").get<double>(), t.Y().value()) << where << ".y";
  EXPECT_EQ(j.at("z").get<double>(), t.Z().value()) << where << ".z";
  EXPECT_EQ(j.at("qw").get<double>(), q.W()) << where << ".qw";
  EXPECT_EQ(j.at("qx").get<double>(), q.X()) << where << ".qx";
  EXPECT_EQ(j.at("qy").get<double>(), q.Y()) << where << ".qy";
  EXPECT_EQ(j.at("qz").get<double>(), q.Z()) << where << ".qz";
}

void ExpectCorners(const wpi::json& j,
                   const std::vector<photon::TargetCorner>& corners,
                   const std::string& where) {
  ASSERT_EQ(j.size(), corners.size()) << where;
  for (size_t i = 0; i < corners.size(); i++) {
    EXPECT_EQ(j[i][0].get<double>(), corners[i].x) << where << "[" << i << "]";
    EXPECT_EQ(j[i][1].get<double>(), corners[i].y) << where << "[" << i << "]";
  }
}

void CheckFixture(const std::string& name) {
  SCOPED_TRACE(name);
  auto fixture = ReadJson(FixtureDir() / (name + ".json"));
  auto bytes = FromHex(fixture.at("bytes").get<std::string>());
  const auto& expected = fixture.at("result");

  photon::Packet packet{bytes};
  auto result = packet.Unpack<photon::PhotonPipelineResult>();

  const auto& meta = expected.at("metadata");
  EXPECT_EQ(meta.at("sequenceID").get<int64_t>(), result.metadata.sequenceID);
  EXPECT_EQ(meta.at("captureTimestampMicros").get<int64_t>(),
            result.metadata.captureTimestampMicros);
  EXPECT_EQ(meta.at("publishTimestampMicros").get<int64_t>(),
            result.metadata.publishTimestampMicros);
  EXPECT_EQ(meta.at("timeSinceLastPong").get<int64_t>(),
            result.metadata.timeSinceLastPong);

  const auto& targets = expected.at("targets");
  ASSERT_EQ(targets.size(), result.targets.size());
  for (size_t i = 0; i < targets.size(); i++) {
    const auto& e = targets[i];
    const auto& a = result.targets[i];
    std::string w = "targets[" + std::to_string(i) + "]";
    EXPECT_EQ(e.at("yaw").get<double>(), a.yaw) << w;
    EXPECT_EQ(e.at("pitch").get<double>(), a.pitch) << w;
    EXPECT_EQ(e.at("area").get<double>(), a.area) << w;
    EXPECT_EQ(e.at("skew").get<double>(), a.skew) << w;
    EXPECT_EQ(e.at("fiducialId").get<int32_t>(), a.fiducialId) << w;
    EXPECT_EQ(e.at("objDetectId").get<int32_t>(), a.objDetectId) << w;
    EXPECT_EQ(static_cast<float>(e.at("objDetectConf").get<double>()),
              a.objDetectConf)
        << w;
    EXPECT_EQ(e.at("poseAmbiguity").get<double>(), a.poseAmbiguity) << w;
    ExpectTransform(e.at("bestCameraToTarget"), a.bestCameraToTarget,
                    w + ".best");
    ExpectTransform(e.at("altCameraToTarget"), a.altCameraToTarget, w + ".alt");
    ExpectCorners(e.at("minAreaRectCorners"), a.minAreaRectCorners,
                  w + ".minAreaRectCorners");
    ExpectCorners(e.at("detectedCorners"), a.detectedCorners,
                  w + ".detectedCorners");
  }

  const auto& mt = expected.at("multitagResult");
  ASSERT_EQ(!mt.is_null(), result.multitagResult.has_value());
  if (!mt.is_null()) {
    const auto& pose = mt.at("estimatedPose");
    const auto& a = result.multitagResult->estimatedPose;
    ExpectTransform(pose.at("best"), a.best, "multitag.best");
    ExpectTransform(pose.at("alt"), a.alt, "multitag.alt");
    EXPECT_EQ(pose.at("bestReprojErr").get<double>(), a.bestReprojErr);
    EXPECT_EQ(pose.at("altReprojErr").get<double>(), a.altReprojErr);
    EXPECT_EQ(pose.at("ambiguity").get<double>(), a.ambiguity);
    const auto& ids = mt.at("fiducialIDsUsed");
    ASSERT_EQ(ids.size(), result.multitagResult->fiducialIDsUsed.size());
    for (size_t i = 0; i < ids.size(); i++) {
      EXPECT_EQ(ids[i].get<int>(), result.multitagResult->fiducialIDsUsed[i]);
    }
  }

  // Re-encoding gives exactly the bytes Java produced.
  photon::Packet out;
  out.Pack<photon::PhotonPipelineResult>(result);
  EXPECT_EQ(bytes, out.GetData()) << "C++ re-encodes different bytes";
}
}  // namespace

TEST(PacketFixtureTest, ManifestMatchesCppSchema) {
  ASSERT_FALSE(FixtureDir().empty()) << "test-resources not found";
  auto manifest = ReadJson(FixtureDir() / "manifest.json");
  EXPECT_EQ(
      manifest.at("messageVersion").get<std::string>(),
      std::string{
          photon::SerdeType<photon::PhotonPipelineResult>::GetSchemaHash()});
  EXPECT_GE(manifest.at("fixtures").size(), 5u);
}

TEST(PacketFixtureTest, AllFixturesDecodeAndReencode) {
  ASSERT_FALSE(FixtureDir().empty()) << "test-resources not found";
  auto manifest = ReadJson(FixtureDir() / "manifest.json");
  for (const auto& name : manifest.at("fixtures")) {
    CheckFixture(name.get<std::string>());
  }
}
