"""photonvision-vio simulator: FRC scenarios -> EuRoC-layout datasets (development only).

Everything here except `frcsim.render.blender_scene` runs without a renderer, so trajectories,
IMU synthesis, export and validation are testable with plain pytest.
"""

__version__ = "0.1.0"
