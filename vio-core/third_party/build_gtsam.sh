#!/usr/bin/env bash
# photonvision-vio: build GTSAM as static libraries for vio-core's sliding-window bundle
# adjustment (vio-core/STEREO_VO_PORT.md).
#
#   vio-core/third_party/build_gtsam.sh <platform> <wpimath-eigen-dir>
#     platform:          windowsx86-64 | linuxx86-64 | linuxarm64 (native builds only)
#     wpimath-eigen-dir: the directory that holds WPILib's Eigen/ headers (the wpimath headers
#                        artifact); GTSAM must use the same Eigen as wpimath
#
# Source: build/third_party/gtsam-$GTSAM_VERSION (the GitHub release tarball, unpacked).
# Output: build/third_party/gtsam/<platform>/{include,lib/release,lib/debug}
#
# Settings: no Boost, no TBB, no unstable module, no tests or examples, portable code (no
# -march=native), static libraries with the runtime WPILib uses (/MD, /MDd on Windows).
set -euo pipefail

GTSAM_VERSION=${GTSAM_VERSION:-4.3.0}
platform=${1:?platform}
eigen_dir=${2:?wpimath Eigen header directory}
repo=$(cd "$(dirname "$0")/../.." && pwd)
src=$repo/build/third_party/gtsam-$GTSAM_VERSION
out=$repo/build/third_party/gtsam/$platform
work=$repo/build/third_party/gtsam-build/$platform
if command -v cygpath >/dev/null; then  # Git Bash: Windows tools need C:/ paths
  repo=$(cygpath -m "$repo"); eigen_dir=$(cygpath -m "$eigen_dir")
  src=$repo/build/third_party/gtsam-$GTSAM_VERSION
  out=$repo/build/third_party/gtsam/$platform
  work=$repo/build/third_party/gtsam-build/$platform
fi
[ -f "$src/CMakeLists.txt" ] || { echo "no GTSAM source at $src"; exit 1; }
[ -f "$eigen_dir/Eigen/Core" ] || { echo "no Eigen/Core under $eigen_dir"; exit 1; }

# A minimal Eigen3Config.cmake pointing at wpimath's Eigen
eigen_cfg=$work/eigen3-config
mkdir -p "$eigen_cfg"
# The version defines live in Eigen/Version in newer Eigen, Macros.h in older
ver=$(cat "$eigen_dir/Eigen/Version" "$eigen_dir/Eigen/src/Core/util/Macros.h" 2>/dev/null \
  | grep -E '^#define EIGEN_(WORLD|MAJOR|MINOR)_VERSION' | head -3 | awk '{print $3}' | paste -sd.)
[ -n "$ver" ] || { echo "cannot read the Eigen version under $eigen_dir"; exit 1; }
cat > "$eigen_cfg/Eigen3Config.cmake" <<EOF
set(Eigen3_VERSION "$ver")
set(EIGEN3_VERSION "$ver")
set(EIGEN3_INCLUDE_DIR "$eigen_dir")
if(NOT TARGET Eigen3::Eigen)
  add_library(Eigen3::Eigen INTERFACE IMPORTED)
  set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "$eigen_dir")
endif()
EOF
cat > "$eigen_cfg/Eigen3ConfigVersion.cmake" <<EOF
set(PACKAGE_VERSION "$ver")
set(PACKAGE_VERSION_COMPATIBLE TRUE)
EOF

common=(
  -DGTSAM_USE_SYSTEM_EIGEN=ON -DEigen3_DIR="$eigen_cfg"
  -DGTSAM_USE_BOOST_FEATURES=OFF -DGTSAM_ENABLE_BOOST_SERIALIZATION=OFF
  -DGTSAM_WITH_TBB=OFF -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_BUILD_TESTS=OFF
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_TIMING_ALWAYS=OFF -DGTSAM_BUILD_PYTHON=OFF
  -DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
  -DGTSAM_BUILD_WITH_PRECOMPILED_HEADERS=OFF -DGTSAM_BUILD_WITH_CCACHE=OFF
  -DGTSAM_BUILD_TYPE_POSTFIXES=OFF -DGTSAM_FORCE_STATIC_LIB=ON -DBUILD_SHARED_LIBS=OFF
  -DGTSAM_ALLOW_DEPRECATED_SINCE_V43=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON
)

build_type() {  # build_type <Release|Debug> <lib subdir>
  local cfg=$1 sub=$2 dir=$work/$1
  local gen=()
  if [[ $platform == windows* ]]; then
    gen=(-G "Visual Studio 17 2022" -A x64
         "-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded\$<\$<CONFIG:Debug>:Debug>DLL")
  else
    gen=(-G "$(command -v ninja >/dev/null && echo Ninja || echo 'Unix Makefiles')"
         -DCMAKE_BUILD_TYPE="$cfg")
  fi
  cmake -S "$src" -B "$dir" "${gen[@]}" "${common[@]}" \
    -DCMAKE_INSTALL_PREFIX="$work/install-$cfg"
  cmake --build "$dir" --config "$cfg" --parallel "$(nproc 2>/dev/null || echo 8)" --target install
  mkdir -p "$out/lib/$sub"
  # CppUnitLite is GTSAM's own test framework: not needed
  find "$work/install-$cfg/lib" -maxdepth 1 \( -name '*.lib' -o -name '*.a' \) \
    ! -iname '*CppUnitLite*' -exec cp {} "$out/lib/$sub/" \;
}

build_type Release release
rm -rf "$out/include"
cp -r "$work/install-Release/include" "$out/include"
[[ ${GTSAM_SKIP_DEBUG:-} == 1 ]] || build_type Debug debug
echo "GTSAM $GTSAM_VERSION ($platform, Eigen $ver from wpimath) -> $out"
ls "$out/lib/"*
