import { defineStore } from "pinia";
import axios from "axios";
import { useStateStore } from "@/stores/StateStore";
import { appendToPath } from "@/lib/VioUtils";
import type { VioDescription, VioImuPreset, VioRecording, VioSettings, VioStatus } from "@/types/VioTypes";
import { CalibrationBoardTypes, CalibrationTagFamilies } from "@/types/SettingTypes";

export interface VioCalibrationBoard {
  patternWidth: number;
  patternHeight: number;
  squareSizeIn: number;
  markerSizeIn: number;
  boardType: CalibrationBoardTypes;
  tagFamily: CalibrationTagFamilies;
  useOldPattern: boolean;
}

interface VioStore {
  /** As saved on the server; undefined until loaded */
  settings?: VioSettings;
  imuPresets: VioImuPreset[];
  unavailable: string | null;
  status?: VioStatus;
  /** Where the robot has been, seen from above (m) */
  path: [number, number][];
  /** Finished recordings on the device, newest first */
  recordings: VioRecording[];
  /** The board the calibrations use */
  board: VioCalibrationBoard;
}

export const useVioStore = defineStore("vio", {
  state: (): VioStore => ({
    settings: undefined,
    imuPresets: [],
    unavailable: null,
    status: undefined,
    path: [],
    recordings: [],
    board: {
      patternWidth: 8,
      patternHeight: 8,
      squareSizeIn: 1,
      markerSizeIn: 0.75,
      boardType: CalibrationBoardTypes.Charuco,
      tagFamily: CalibrationTagFamilies.Dict_4X4_1000,
      useOldPattern: false
    }
  }),
  getters: {
    calibrating(): boolean {
      return this.status !== undefined && this.status.activity.endsWith("_CALIBRATION");
    }
  },
  actions: {
    updateStatusFromWebsocket(data: VioStatus) {
      const before = this.status;
      this.status = data;
      const frame = data.frame;
      if (data.activity !== "RUNNING") this.path = [];
      else if (frame?.status === "running" && frame.pose) {
        this.path = appendToPath(this.path, frame.pose[0], frame.pose[1]);
      }
      // Changed here, by a calibration, or in another browser
      if (this.settings && before?.settingsRevision !== data.settingsRevision) this.load();
    },
    async load() {
      try {
        const { data } = await axios.get<VioDescription>("/vio");
        this.settings = data.settings;
        this.imuPresets = data.imuPresets;
        this.unavailable = data.unavailable;
      } catch (error) {
        this.showError(error);
      }
    },
    async loadRecordings() {
      try {
        this.recordings = (await axios.get<VioRecording[]>("/vio/recordings")).data;
      } catch (error) {
        this.showError(error);
      }
    },
    /** Resolves to whether it worked; the server's message is shown either way. */
    async post(path: string, body?: object): Promise<boolean> {
      try {
        const { data } = await axios.post("/vio/" + path, body);
        if (data) useStateStore().showSnackbarMessage({ message: data, color: "success" });
        return true;
      } catch (error) {
        this.showError(error);
        return false;
      }
    },
    showError(error: unknown) {
      const text = axios.isAxiosError(error) ? error.response?.data : undefined;
      useStateStore().showSnackbarMessage({
        message: typeof text === "string" && text ? text : "The backend did not answer.",
        color: "error",
        timeout: 6000
      });
    },
    saveSettings(settings: VioSettings) {
      return this.post("settings", settings);
    },
    setEnabled(enabled: boolean) {
      return this.settings ? this.saveSettings({ ...this.settings, enabled }) : Promise.resolve(false);
    },
    async reset() {
      if (await this.post("reset")) this.path = [];
    }
  }
});
