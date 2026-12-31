# Third-party notices

This file lists third-party code adapted into photonvision-vio beyond what PhotonVision already ships. Licenses for PhotonVision's own dependencies are in [ExternalLicenses/](ExternalLicenses/).

## Stereo_VO

- Source: https://github.com/Tim-HW/Stereo_VO
- License: MIT
- Use: reference design and ported algorithms for `vio-core/`. The code is being rewritten in C++, and its ROS plumbing replaced with WPILib types and NetworkTables.

Every file in `vio-core/` that contains code adapted from Stereo_VO keeps the original copyright line (`Copyright (c) 2026 Timothée Fréville`) and the MIT permission notice in its header, below the GPL header. The full license text is in [ExternalLicenses/Stereo_VO-License](ExternalLicenses/Stereo_VO-License).

Adapted files (see [vio-core/STEREO_VO_PORT.md](vio-core/STEREO_VO_PORT.md)):

- `vio-core/src/main/native/{include/vio,cpp}/StereoConfig.*`
- `vio-core/src/main/native/{include/vio,cpp}/StereoOdometry.*`
- `vio-core/src/main/native/{include/vio,cpp}/frontend/FeatureTracker.*`, `frontend/StereoMatcher.*`
- `vio-core/src/main/native/{include/vio,cpp}/motion/PnpMotion.*`
- `vio-core/src/main/native/{include/vio,cpp}/backend/SlidingWindowBA.*`

## GTSAM

- Source: https://github.com/borglab/gtsam, release 4.3.0
- License: BSD-2-Clause; the libraries it compiles in are CCOLAMD (BSD-3-Clause), SuiteSparse_config (no restrictions), METIS (Apache 2.0) and cephes (MIT)
- Use: the sliding-window bundle adjustment in `vio-core` (`vio/backend/SlidingWindowBA.h`). Not vendored: [vio-core/third_party/build_gtsam.sh](vio-core/third_party/build_gtsam.sh) builds it from the release tarball into `build/third_party/gtsam/`, and vio-core links it statically where that build exists. License texts: [ExternalLicenses/GTSAM-License](ExternalLicenses/GTSAM-License).

## NAPA

- Source: https://github.com/zwatx/NAPA, release 1.1.0 (`napa_vision-1.1.0.tar.gz` on PyPI)
- License: GPL-3.0-only, Copyright (c) 2026 Zachary Wilson, NAPA's author. Copies and works based on NAPA must keep its notice and this credit.
- Use: finds AprilTags in the AprilTag pipelines and in `vio-core`. Vendored in [vio-core/third_party/napa](vio-core/third_party/napa) without its Python parts; of its files only `families.h` is changed, to keep just the tag families PhotonVision offers. License texts, including the AprilTag library's for the families' codes: [ExternalLicenses/NAPA-License](ExternalLicenses/NAPA-License).

## XFeat

- Source: https://github.com/verlab/accelerated_features ("XFeat: Accelerated Features for Lightweight Image Matching", Potje et al., CVPR 2024)
- License: Apache-2.0
- Use: optional, for finding lost features and knowing places again in `vio-core` (`vio/frontend/XFeat.h`). [vio-core/models/xfeat.rnpu](vio-core/models/xfeat.rnpu) holds its trained weights, converted for the NPU by [devTools/xfeat](devTools/xfeat). License text: [ExternalLicenses/XFeat-License](ExternalLicenses/XFeat-License).

## RCDL

- Source: https://github.com/ruisv/rcdl, commit e1230a5cdc76b94da20c6781ab3164470083ca7c
- License: Apache-2.0
- Use: runs XFeat on the NPU of an RK3588. Only its open NPU runtime is vendored, unchanged, in [vio-core/third_party/rcdl](vio-core/third_party/rcdl). License text: [ExternalLicenses/RCDL-License](ExternalLicenses/RCDL-License).
