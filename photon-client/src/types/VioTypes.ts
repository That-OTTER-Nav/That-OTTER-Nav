// Companions to org.photonvision.vision.vio in Java

export interface VioMount {
  x: number;
  y: number;
  z: number;
  rollDeg: number;
  pitchDeg: number;
  yawDeg: number;
}

export interface VioStereoCalibration {
  leftCamera: string;
  rightCamera: string;
  width: number;
  height: number;
  baselineMeters: number;
  rmsPixels: number;
  rowErrorPixels: number;
  snapshots: number;
}

export interface VioImuCalibration {
  timeOffsetMs: number;
  timeOffsetSigmaMs: number;
  rotationSigmaDeg: number;
  residualDegPerSec: number;
}

export type VioMode = "CAMERAS_ONLY" | "CAMERAS_AND_IMU";

export type VioImuSource = "ROBOT" | "THIS_DEVICE";

export interface VioSettings {
  enabled: boolean;
  leftCamera: string;
  rightCamera: string;
  maxSkewMs: number;
  mode: VioMode;
  robotToCamera: VioMount;
  imuToCamera: VioMount;
  imuPreset: string;
  imuNoiseScale: number;
  imuSource: VioImuSource;
  imuTopic: string;
  useTags: boolean;
  tagSizeMeters: number;
  mapReuse: boolean;
  stereo: VioStereoCalibration | null;
  imuCalibration: VioImuCalibration | null;
}

export interface VioImuPreset {
  name: string;
  device: string;
}

/** GET /api/vio */
export interface VioDescription {
  settings: VioSettings;
  imuPresets: VioImuPreset[];
  unavailable: string | null;
}

/** One stereo pair's result, from the estimator itself (vio-core's LiveVio.h). */
export interface VioFrame {
  status: "waitingForImu" | "waitingForTag" | "running";
  /** x, y, z (m), then the rotation as a quaternion w, x, y, z */
  pose?: number[];
  /** x (m), y (m), heading (rad) */
  stdDevs?: number[];
  velocity?: number[];
  features?: number;
  inliers?: number;
  voLost?: boolean;
  tagsSeen?: number;
  tagsUsed?: number;
  timeOffsetMs?: number;
  timeOffsetSigmaMs?: number;
  /** The pose is on the field, not measured from where VIO started */
  onField?: boolean;
  computeMs?: number;
}

export interface VioStereoProgress {
  snapshots: number;
  minSnapshots: number;
  waiting: boolean;
  leftCorners?: number;
  rightCorners?: number;
  commonCorners?: number;
  steady?: boolean;
  usable?: boolean;
}

export interface VioImuProgress {
  ok: boolean;
  problem: string;
  timeOffsetMs: number;
  timeOffsetSigmaMs: number;
  rotationSigmaDeg: number;
  residualDegPerSec: number;
  /** Turning seen so far about the camera's pitch, yaw and roll axes (deg) */
  turnedDeg: number[];
  mount: VioMount;
}

/** The recording that is running */
export interface VioRecordingProgress {
  name: string;
  seconds: number;
  pairs: number;
  /** Pairs left out because compressing or writing them took too long */
  dropped: number;
  imuReadings: number;
  bytes: number;
  freeBytes: number;
}

/** GET /api/vio/recordings, newest first */
export interface VioRecording {
  name: string;
  seconds: number;
  pairs: number;
  bytes: number;
  /** False if it was cut off, by the power for instance */
  complete: boolean;
}

export type VioActivity = "OFF" | "RUNNING" | "STEREO_CALIBRATION" | "IMU_CALIBRATION";

/** "vio" on the websocket */
export interface VioStatus {
  activity: VioActivity;
  /** Goes up when the saved settings change */
  settingsRevision: number;
  warnings: string[];
  leftFps?: number;
  rightFps?: number;
  pairFps?: number;
  imuHz?: number;
  skewMs?: number;
  latencyMs?: number;
  frame?: VioFrame;
  stereo?: VioStereoProgress;
  imu?: VioImuProgress;
  recording?: VioRecordingProgress;
}
