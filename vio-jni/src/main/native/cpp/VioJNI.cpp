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

#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>

#include "org_photonvision_vio_VioJNI.h"
#include "vio/live/LiveVio.h"

namespace {

// Runs f, turning a C++ exception into a Java one
template <typename F>
auto Guard(JNIEnv* env, F&& f) -> decltype(f()) {
  try {
    return f();
  } catch (const std::exception& e) {
    env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"),
                  e.what());
  }
  return decltype(f())();
}

std::string ToString(JNIEnv* env, jstring s) {
  const char* chars = env->GetStringUTFChars(s, nullptr);
  std::string out = chars ? chars : "";
  if (chars) env->ReleaseStringUTFChars(s, chars);
  return out;
}

template <typename T>
void AddImu(JNIEnv* env, T* target, jlongArray times, jdoubleArray values) {
  const jsize n = env->GetArrayLength(times);
  if (env->GetArrayLength(values) != 6 * n) {
    env->ThrowNew(env->FindClass("java/lang/IllegalArgumentException"),
                  "six values are needed for each IMU reading");
    return;
  }
  std::vector<jlong> t(n);
  std::vector<jdouble> v(6 * n);
  env->GetLongArrayRegion(times, 0, n, t.data());
  env->GetDoubleArrayRegion(values, 0, 6 * n, v.data());
  for (jsize i = 0; i < n; ++i) {
    vio::ImuSample s;
    s.timestamp_ns = t[i];
    s.has_gyro = s.has_accel = true;
    s.gyro = vio::Vec3(v[6 * i], v[6 * i + 1], v[6 * i + 2]);
    s.accel = vio::Vec3(v[6 * i + 3], v[6 * i + 4], v[6 * i + 5]);
    target->AddImu(s);
  }
}

const cv::Mat& Image(jlong address) {
  return *reinterpret_cast<const cv::Mat*>(address);
}

vio::LiveVio* Vio(jlong handle) {
  return reinterpret_cast<vio::LiveVio*>(handle);
}

vio::LiveImuCalibration* Calibration(jlong handle) {
  return reinterpret_cast<vio::LiveImuCalibration*>(handle);
}

}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL
Java_org_photonvision_vio_VioJNI_create
  (JNIEnv* env, jclass, jstring config)
{
  return Guard(env, [&] {
    return reinterpret_cast<jlong>(new vio::LiveVio(ToString(env, config)));
  });
}

JNIEXPORT void JNICALL
Java_org_photonvision_vio_VioJNI_destroy
  (JNIEnv*, jclass, jlong handle)
{
  delete Vio(handle);
}

JNIEXPORT void JNICALL
Java_org_photonvision_vio_VioJNI_addImu
  (JNIEnv* env, jclass, jlong handle, jlongArray times, jdoubleArray values)
{
  AddImu(env, Vio(handle), times, values);
}

JNIEXPORT jboolean JNICALL
Java_org_photonvision_vio_VioJNI_ready
  (JNIEnv*, jclass, jlong handle, jlong stamp)
{
  return Vio(handle)->Ready(stamp);
}

JNIEXPORT void JNICALL
Java_org_photonvision_vio_VioJNI_setFieldPose
  (JNIEnv* env, jclass, jlong handle, jlong id, jlong stamp, jdoubleArray pose,
   jdouble positionSigma, jdouble yawSigma)
{
  Guard(env, [&] {
    if (env->GetArrayLength(pose) != 7) {
      throw std::invalid_argument("a pose has seven values");
    }
    jdouble v[7];
    env->GetDoubleArrayRegion(pose, 0, 7, v);
    vio::Pose T = vio::Pose::Identity();
    T.translation() = vio::Vec3(v[0], v[1], v[2]);
    T.linear() = Eigen::Quaterniond(v[3], v[4], v[5], v[6])
                     .normalized()
                     .toRotationMatrix();
    Vio(handle)->SetFieldPose(id, stamp, T, positionSigma, yawSigma);
  });
}

JNIEXPORT jstring JNICALL
Java_org_photonvision_vio_VioJNI_process
  (JNIEnv* env, jclass, jlong handle, jlong stamp, jlong left, jlong right)
{
  return Guard(env, [&] {
    return env->NewStringUTF(
        Vio(handle)->Process(stamp, Image(left), Image(right)).c_str());
  });
}

JNIEXPORT jlong JNICALL
Java_org_photonvision_vio_VioJNI_createCalibration
  (JNIEnv* env, jclass, jstring config)
{
  return Guard(env, [&] {
    return reinterpret_cast<jlong>(
        new vio::LiveImuCalibration(ToString(env, config)));
  });
}

JNIEXPORT void JNICALL
Java_org_photonvision_vio_VioJNI_destroyCalibration
  (JNIEnv*, jclass, jlong handle)
{
  delete Calibration(handle);
}

JNIEXPORT void JNICALL
Java_org_photonvision_vio_VioJNI_addCalibrationImu
  (JNIEnv* env, jclass, jlong handle, jlongArray times, jdoubleArray values)
{
  AddImu(env, Calibration(handle), times, values);
}

JNIEXPORT void JNICALL
Java_org_photonvision_vio_VioJNI_processCalibration
  (JNIEnv* env, jclass, jlong handle, jlong stamp, jlong left, jlong right)
{
  Guard(env, [&] {
    Calibration(handle)->Process(stamp, Image(left), Image(right));
  });
}

JNIEXPORT jstring JNICALL
Java_org_photonvision_vio_VioJNI_solveCalibration
  (JNIEnv* env, jclass, jlong handle)
{
  return Guard(env, [&] {
    return env->NewStringUTF(Calibration(handle)->Solve().c_str());
  });
}

}  // extern "C"
