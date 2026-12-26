// @vitest-environment happy-dom
import { afterEach, describe, expect, it, vi } from "vitest";
import { mountComponent, setUpCameras } from "@/__tests__/mountComponent";
import PhotonCameraStream from "@/components/app/photon-camera-stream.vue";
import { useStateStore } from "@/stores/StateStore";
import { useCameraSettingsStore } from "@/stores/settings/CameraSettingsStore";

describe("Camera stream", () => {
  afterEach(() => vi.useRealTimers());

  const mountStream = () => {
    vi.useFakeTimers();
    vi.spyOn(console, "error").mockImplementation(() => {});
    setUpCameras();
    useStateStore().backendConnected = true;
    const cameraSettings = useCameraSettingsStore().currentCameraSettings;
    cameraSettings.stream = { inputPort: 1181, outputPort: 1182 };
    return mountComponent(PhotonCameraStream, { streamType: "Raw", id: "raw", cameraSettings });
  };

  it("tries again after an error", async () => {
    const wrapper = mountStream();
    const img = wrapper.find("img");
    const src = img.element.src;
    expect(src).toContain(":1181/");
    await img.trigger("error");
    img.element.src = "";
    vi.runAllTimers();
    expect(img.element.src).toBe(src);
  });

  it("gives up quietly once it is gone", async () => {
    const wrapper = mountStream();
    await wrapper.find("img").trigger("error");
    wrapper.unmount();
    expect(() => vi.runAllTimers()).not.toThrow();
  });
});
