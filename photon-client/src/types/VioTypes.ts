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
  /** Those used; the others taken did not fit them. 0: from a file */
  snapshots: number;
  taken: number;
  /** What driving showed it to be off by; null until then */
  learned: { offset: number; offsetSigma: number; slope: number; slopeSigma: number } | null;
}

export interface VioImuCalibration {
  timeOffsetMs: number;
  timeOffsetSigmaMs: number;
  rotationSigmaDeg: number;
  residualDegPerSec: number;
  /** How well a rig calibration knows imuToCamera's x, y and z (m); null if they were typed in */
  positionSigmaMeters: number[] | null;
}

/** Which way is up on the robot, for starts in motion */
export interface VioLevelCalibration {
  /** The direction in the IMU's axes that points up when the robot stands level */
  up: number[];
  /** Found standing still, else while driving */
  atRest: boolean;
  seconds: number;
  /** How far the robot tilted meanwhile (deg RMS) */
  spreadDeg: number;
  /** From what robotToCamera says (deg); null if that was not set */
  mountingDeg: number | null;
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
  accelNoiseScale: number;
  imuSource: VioImuSource;
  imuTopic: string;
  useTags: boolean;
  tagSizeMeters: number;
  mapReuse: boolean;
  learnStereoError: boolean;
  tightFusion: boolean;
  /** Off by default, and only on an RK3588: they need its NPU */
  xfeatRecover: boolean;
  xfeatPlaces: boolean;
  /** 0: the cameras' own size */
  trackingWidth: number;
  stereo: VioStereoCalibration | null;
  imuCalibration: VioImuCalibration | null;
  level: VioLevelCalibration | null;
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
  /** Learned: what the stereo calibration is off by, in the middle of the image; pixels of the camera's own size */
  disparityOffsetPx?: number;
  disparityOffsetSigmaPx?: number;
  /** The pose is on the field, not measured from where VIO started */
  onField?: boolean;
  computeMs?: number;
}

export interface VioStereoProgress {
  snapshots: number;
  minSnapshots: number;
  goodSnapshots: number;
  waiting: boolean;
  /** Which cells of each image the board has been in, row by row */
  leftCoverage?: boolean[];
  rightCoverage?: boolean[];
  coverageColumns: number;
  /** The share of the cells to reach */
  goodCoverage: number;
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

export interface VioLevelProgress extends VioLevelCalibration {
  ok: boolean;
  problem: string;
  /** 0 to 1 */
  progress: number;
}

/** Sigmas are along x, y and z of the left camera, or of the IMU for "imu" */
export interface VioRigProgress {
  state: "RECORDING" | "SOLVING" | "DONE" | "FAILED";
  usesImu: boolean;
  imuReadings: number;
  /** What went wrong, or what is missing */
  message: string;
  // From the first image pair on
  seconds?: number;
  leftUsable?: boolean;
  rightUsable?: boolean;
  views?: number;
  stereoViews?: number;
  turnedDeg?: number[];
  // Results
  stereo?: {
    baselineMeters: number;
    rowErrorPixels: number;
    rmsPixels: number;
    snapshots: number;
    positionSigma: number[];
    rotationSigmaDeg: number[];
  };
  imu?: {
    imuToCamera: VioMount;
    /** False along an axis the motion did not show: that distance is as it was */
    measured: boolean[];
    calibration: VioImuCalibration;
    views: number;
  };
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

export type VioActivity =
  | "OFF"
  | "RUNNING"
  | "STEREO_CALIBRATION"
  | "IMU_CALIBRATION"
  | "LEVEL_CALIBRATION"
  | "RIG_CALIBRATION";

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
  /** The share of the IMU's readings that is missing, 0 to 1, over the last ten seconds */
  imuMissing?: number;
  imuLongestGapMs?: number;
  skewMs?: number;
  latencyMs?: number;
  frame?: VioFrame;
  stereo?: VioStereoProgress;
  imu?: VioImuProgress;
  level?: VioLevelProgress;
  rig?: VioRigProgress;
  recording?: VioRecordingProgress;
}
