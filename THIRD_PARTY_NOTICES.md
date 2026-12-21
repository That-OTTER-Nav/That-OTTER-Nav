# Third-party notices

This file lists third-party code adapted into photonvision-vio beyond what PhotonVision already ships. Licenses for PhotonVision's own dependencies are in [ExternalLicenses/](ExternalLicenses/).

## Stereo_VO

- Source: https://github.com/Tim-HW/Stereo_VO
- License: MIT
- Use: reference design and ported algorithms for `vio-core/`. The code is being rewritten in C++, and its ROS plumbing replaced with WPILib types and NetworkTables.

Every file in `vio-core/` that contains code adapted from Stereo_VO must keep the original copyright line and the MIT permission notice in its header. The full license text goes in `ExternalLicenses/Stereo_VO-License` when the first adapted file lands.
