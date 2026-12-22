"""Renderer backends. Each takes a scene manifest and yields linear-light images of the padded,
undistorted camera, frame by frame: blender (GPU, Cycles/OptiX or EEVEE), opencv (tags only,
CPU, for tests and quick runs) and none (no images: IMU, ground truth and odometry only)."""
