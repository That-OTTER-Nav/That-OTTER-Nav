// @vitest-environment happy-dom
import { beforeEach, describe, expect, it, vi } from "vitest";
import { mountComponent, setUpCameras } from "@/__tests__/mountComponent";
import VioSetupCard from "@/components/vio/VioSetupCard.vue";
import VioStatusCard from "@/components/vio/VioStatusCard.vue";
import { useVioStore } from "@/stores/VioStore";
import type { VioFrame, VioImuSource, VioSettings } from "@/types/VioTypes";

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
    imuSource,
    imuTopic: "/photonvision/vio/imu",
    useTags: false,
    tagSizeMeters: 0.1651,
    mapReuse: true,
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
});
