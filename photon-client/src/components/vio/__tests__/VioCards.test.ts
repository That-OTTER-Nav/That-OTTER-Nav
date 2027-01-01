// @vitest-environment happy-dom
import { beforeEach, describe, expect, it, vi } from "vitest";
import { mountComponent, setUpCameras } from "@/__tests__/mountComponent";
import PvSelect from "@/components/common/pv-select.vue";
import VioSetupCard from "@/components/vio/VioSetupCard.vue";
import VioLevelCalibrationCard from "@/components/vio/VioLevelCalibrationCard.vue";
import VioStatusCard from "@/components/vio/VioStatusCard.vue";
import VioStereoCalibrationCard from "@/components/vio/VioStereoCalibrationCard.vue";
import { useVioStore } from "@/stores/VioStore";
import { CalibrationBoardTypes } from "@/types/SettingTypes";
import type { VioFrame, VioImuSource, VioLevelProgress, VioRigProgress, VioSettings } from "@/types/VioTypes";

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
    tightFusion: false,
    xfeatRecover: false,
    xfeatPlaces: false,
    trackingWidth: 640,
    stereo: null,
    imuCalibration: null,
    level: null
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

  it("offers XFeat for places only when places are recognized", () => {
    const text = (mapReuse: boolean) => {
      useVioStore().settings = { ...settings("ROBOT"), mapReuse };
      const wrapper = mountComponent(VioSetupCard);
      const out = wrapper.text();
      wrapper.unmount();
      return out;
    };
    expect(text(true)).toContain("Recognize Places with XFeat");
    expect(text(false)).not.toContain("Recognize Places with XFeat");
    expect(text(false)).toContain("Recover Lost Features with XFeat");
  });

  it("shows where the board has been in each image", () => {
    const vio = useVioStore();
    vi.spyOn(vio, "load").mockResolvedValue();
    vio.settings = settings("ROBOT");
    const show = (snapshots: number, seen: number) => {
      const cells = Array.from({ length: 40 }, (_, i) => i < seen);
      vio.updateStatusFromWebsocket({
        activity: "STEREO_CALIBRATION",
        settingsRevision: 0,
        warnings: [],
        stereo: {
          snapshots,
          minSnapshots: 8,
          goodSnapshots: 20,
          waiting: false,
          leftCoverage: cells,
          rightCoverage: cells,
          coverageColumns: 8,
          goodCoverage: 0.85
        }
      });
      const wrapper = mountComponent(VioStereoCalibrationCard);
      const out = { text: wrapper.text(), seen: wrapper.findAll(".coverage > .seen").length };
      wrapper.unmount();
      return out;
    };
    expect(show(3, 10).text).toContain("3 of at least 8");
    const later = show(9, 36);
    expect(later.text).toContain("9 of about 20");
    expect(later.text).toContain("90% left, 90% right");
    expect(later.seen).toBeGreaterThan(0);
  });

  it("explains each type of stereo calibration, and asks for a board that works", async () => {
    const vio = useVioStore();
    vio.settings = settings("ROBOT");
    const wrapper = mountComponent(VioStereoCalibrationCard);
    expect(wrapper.text()).toContain("refines both lenses");
    expect(wrapper.text()).toContain("Start Calibration");
    wrapper.findComponent(PvSelect).vm.$emit("update:modelValue", 1);
    await wrapper.vm.$nextTick();
    expect(wrapper.text()).toContain("where the left camera sits on the IMU");
    expect(wrapper.text()).toContain("Start Recording");
    expect(wrapper.text()).not.toContain("needs a ChArUco board");
    vio.board.boardType = CalibrationBoardTypes.Chessboard;
    await wrapper.vm.$nextTick();
    expect(wrapper.text()).toContain("needs a ChArUco board");
    vio.board.boardType = CalibrationBoardTypes.Charuco;
    vio.settings.mode = "CAMERAS_ONLY";
    await wrapper.vm.$nextTick();
    expect(wrapper.text()).toContain("Recording: cameras only");
    expect(wrapper.text()).not.toContain("on the IMU");
    wrapper.unmount();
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
      const wrapper = mountComponent(VioStereoCalibrationCard);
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

  it("offers a level calibration once there is a result", () => {
    const vio = useVioStore();
    vi.spyOn(vio, "load").mockResolvedValue();
    vio.settings = settings("ROBOT");
    const show = (level: Partial<VioLevelProgress>) => {
      vio.updateStatusFromWebsocket({
        activity: "LEVEL_CALIBRATION",
        settingsRevision: 0,
        warnings: [],
        level: {
          ok: false,
          problem: "",
          progress: 0,
          up: [0, 0, 1],
          atRest: false,
          seconds: 0,
          spreadDeg: 0,
          mountingDeg: null,
          ...level
        }
      });
      const wrapper = mountComponent(VioLevelCalibrationCard);
      const out = wrapper.text();
      wrapper.unmount();
      return out;
    };
    expect(show({ problem: "The robot tilts too much." })).toContain("tilts too much");
    expect(show({ ok: true, atRest: true, mountingDeg: 0.4 })).toContain("standing still");
    expect(show({ ok: true, atRest: true, mountingDeg: 0.4 })).not.toContain("That is a lot");
    expect(show({ ok: true, atRest: true, mountingDeg: 12 })).toContain("That is a lot");
    // On a slope, with nothing entered to compare with
    const slope = [0.252, 0, 0.968];
    expect(show({ ok: true, atRest: true, up: slope })).toContain("stood on a slope");
    expect(show({ ok: true, atRest: true, up: slope, mountingDeg: 0.4 })).not.toContain("stood on a slope");
    expect(show({ ok: true, atRest: true })).not.toContain("stood on a slope");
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

  it("shows how many IMU readings are missing once it is known", () => {
    const vio = useVioStore();
    vi.spyOn(vio, "load").mockResolvedValue();
    vio.settings = settings("ROBOT");
    const text = (gaps: { imuMissing?: number; imuLongestGapMs?: number }) => {
      vio.updateStatusFromWebsocket({ activity: "RUNNING", settingsRevision: 0, warnings: [], imuHz: 138, ...gaps });
      const wrapper = mountComponent(VioStatusCard);
      const out = wrapper.text();
      wrapper.unmount();
      return out;
    };
    expect(text({})).toContain("138 per second");
    expect(text({})).not.toContain("missing");
    expect(text({ imuMissing: 0.314, imuLongestGapMs: 64.6 })).toContain("31%, longest gap 65 ms");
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
