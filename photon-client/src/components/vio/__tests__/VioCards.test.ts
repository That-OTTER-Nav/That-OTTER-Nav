// @vitest-environment happy-dom
import { beforeEach, describe, expect, it, vi } from "vitest";
import { mountComponent, setUpCameras } from "@/__tests__/mountComponent";
import VioSetupCard from "@/components/vio/VioSetupCard.vue";
import VioRigCalibrationCard from "@/components/vio/VioRigCalibrationCard.vue";
import VioStatusCard from "@/components/vio/VioStatusCard.vue";
import { useVioStore } from "@/stores/VioStore";
import type { VioFrame, VioImuSource, VioRigProgress, VioSettings } from "@/types/VioTypes";

const settings = (imuSource: VioImuSource): VioSettings => {
  const mount = { x: 0, y: 0, z: 0, rollDeg: 0, pitchDeg: 0, yawDeg: 0 };
  return {
    enabled: true,
    leftCamera: "left-id",
    rightCamera: "right-id",
    maxSkewMs: 5,
    mode: "CAMERAS_AND_IMU",
    robotToCamera: { ...mount },
    imuToCamera: { ...mount },
    imuPreset: "pigeon2",
    imuNoiseScale: 10,
    accelNoiseScale: 10,
    imuSource,
    imuTopic: "/photonvision/vio/imu",
    useTags: false,
    tagSizeMeters: 0.1651,
    mapReuse: true,
    learnStereoError: true,
    stereo: null,
    imuCalibration: null
  };
};

describe("VIO page", () => {
  beforeEach(setUpCameras);

  it("asks for a topic only when robot code sends the readings", () => {
    useVioStore().settings = settings("ROBOT");
    const robot = mountComponent(VioSetupCard);
    expect(robot.text()).toContain("NetworkTables Topic");
    robot.unmount();

    useVioStore().settings = settings("THIS_DEVICE");
    const device = mountComponent(VioSetupCard);
    expect(device.text()).toContain("IMU Connected To");
    expect(device.text()).not.toContain("NetworkTables Topic");
    device.unmount();
  });

  it("shows what a rig calibration found, and what it did not", () => {
    const vio = useVioStore();
    vi.spyOn(vio, "load").mockResolvedValue();
    vio.settings = settings("ROBOT");
    const show = (rig: Partial<VioRigProgress>) => {
      vio.updateStatusFromWebsocket({
        activity: "RIG_CALIBRATION",
        settingsRevision: 0,
        warnings: [],
        rig: { state: "RECORDING", usesImu: true, imuReadings: 100, message: "", ...rig }
      });
      const wrapper = mountComponent(VioRigCalibrationCard);
      const out = wrapper.text();
      wrapper.unmount();
      return out;
    };
    expect(show({ seconds: 1, leftUsable: true, rightUsable: false })).toContain("The right camera does not see");
    expect(show({ state: "FAILED", message: "No IMU readings came." })).not.toContain("Use These Values");
    const done = show({
      state: "DONE",
      imu: {
        imuToCamera: { x: 0.12, y: 0.05, z: 0.3, rollDeg: 1, pitchDeg: 2, yawDeg: 3 },
        measured: [true, true, false],
        calibration: {
          timeOffsetMs: 8,
          timeOffsetSigmaMs: 0.1,
          rotationSigmaDeg: 0.05,
          residualDegPerSec: 0,
          positionSigmaMeters: [0.004, 0.005, 0.2]
        },
        views: 300
      }
    });
    expect(done).toContain("120 mm");
    expect(done).toContain("± 4 mm");
    expect(done).toContain("not measured, kept as it was");
    expect(done).toContain("Use These Values");
    expect(vio.calibrating).toBe(true);
    const status = mountComponent(VioStatusCard);
    expect(status.text()).toContain("Calibrating the rig");
    status.unmount();
  });

  it("says when the pose is not on the field", () => {
    const vio = useVioStore();
    vi.spyOn(vio, "load").mockResolvedValue();
    vio.settings = settings("ROBOT");
    const text = (onField: boolean) => {
      const frame: VioFrame = { status: "running", pose: [1, 2, 0, 1, 0, 0, 0], stdDevs: [0, 0, 0], onField };
      vio.updateStatusFromWebsocket({ activity: "RUNNING", settingsRevision: 0, warnings: [], frame });
      const wrapper = mountComponent(VioStatusCard);
      const out = wrapper.text();
      wrapper.unmount();
      return out;
    };
    expect(text(false)).toContain("Measured from where the robot was");
    expect(text(true)).not.toContain("Measured from where the robot was");
  });

  it("shows the learned stereo correction once there is one", () => {
    const vio = useVioStore();
    vi.spyOn(vio, "load").mockResolvedValue();
    vio.settings = settings("ROBOT");
    const text = (learned: Partial<VioFrame>) => {
      const frame: VioFrame = { status: "running", pose: [1, 2, 0, 1, 0, 0, 0], stdDevs: [0, 0, 0], ...learned };
      vio.updateStatusFromWebsocket({ activity: "RUNNING", settingsRevision: 0, warnings: [], frame });
      const wrapper = mountComponent(VioStatusCard);
      const out = wrapper.text();
      wrapper.unmount();
      return out;
    };
    expect(text({})).not.toContain("Stereo correction");
    expect(text({ disparityOffsetPx: -0.314, disparityOffsetSigmaPx: 0.12 })).toContain("-0.31 ± 0.12 px");
  });
});
