/*
 * Copyright (C) Photon Vision.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

package org.photonvision.server;

import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.DeserializationFeature;
import com.fasterxml.jackson.databind.ObjectMapper;
import io.javalin.http.Context;
import org.photonvision.common.logging.LogGroup;
import org.photonvision.common.logging.Logger;
import org.photonvision.vision.pipeline.UICalibrationData;
import org.photonvision.vision.vio.VioManager;
import org.photonvision.vision.vio.VioSettings;

/**
 * What the VIO page asks for. The live state goes over the websocket instead ("vio"). Failures the
 * user can do something about come back as 400 with a message to show.
 */
public class VioRequestHandler {
    private static final Logger logger = new Logger(VioRequestHandler.class, LogGroup.WebServer);
    private static final ObjectMapper mapper =
            new ObjectMapper().configure(DeserializationFeature.FAIL_ON_UNKNOWN_PROPERTIES, false);

    private interface Action {
        void run() throws Exception;
    }

    private static void handle(Context ctx, String done, Action action) {
        try {
            action.run();
            ctx.status(200);
            if (done != null) ctx.result(done);
        } catch (IllegalArgumentException | IllegalStateException e) {
            ctx.status(400).result(String.valueOf(e.getMessage()));
        } catch (JsonProcessingException e) {
            ctx.status(400).result("The request could not be read.");
            logger.error("Bad VIO request", e);
        } catch (Exception e) {
            ctx.status(500).result("Something went wrong. The log has the details.");
            logger.error("VIO request failed", e);
        }
    }

    public static void onDescribe(Context ctx) {
        handle(
                ctx, null, () -> ctx.json(mapper.writeValueAsString(VioManager.getInstance().describe())));
    }

    public static void onSettings(Context ctx) {
        handle(
                ctx,
                "VIO settings saved.",
                () ->
                        VioManager.getInstance()
                                .updateSettings(mapper.readValue(ctx.body(), VioSettings.class)));
    }

    public static void onReset(Context ctx) {
        handle(ctx, "VIO started over.", () -> VioManager.getInstance().reset());
    }

    public static void onStereoStart(Context ctx) {
        handle(
                ctx,
                "Stereo calibration started.",
                () ->
                        VioManager.getInstance()
                                .startStereoCalibration(mapper.readValue(ctx.body(), UICalibrationData.class)));
    }

    public static void onStereoSnapshot(Context ctx) {
        handle(ctx, null, () -> VioManager.getInstance().takeStereoSnapshot());
    }

    public static void onStereoUndo(Context ctx) {
        handle(ctx, null, () -> VioManager.getInstance().removeStereoSnapshot());
    }

    public static void onStereoFinish(Context ctx) {
        handle(
                ctx, "Stereo calibration saved.", () -> VioManager.getInstance().finishStereoCalibration());
    }

    public static void onImuStart(Context ctx) {
        handle(ctx, "IMU calibration started.", () -> VioManager.getInstance().startImuCalibration());
    }

    public static void onImuFinish(Context ctx) {
        handle(ctx, "IMU calibration saved.", () -> VioManager.getInstance().finishImuCalibration());
    }

    public static void onLevelStart(Context ctx) {
        handle(
                ctx, "Level calibration started.", () -> VioManager.getInstance().startLevelCalibration());
    }

    public static void onLevelFinish(Context ctx) {
        handle(
                ctx, "Level calibration saved.", () -> VioManager.getInstance().finishLevelCalibration());
    }

    public static void onRigStart(Context ctx) {
        handle(
                ctx,
                "Rig calibration started.",
                () ->
                        VioManager.getInstance()
                                .startRigCalibration(mapper.readValue(ctx.body(), UICalibrationData.class)));
    }

    public static void onRigFinish(Context ctx) {
        handle(ctx, null, () -> VioManager.getInstance().finishRigCalibration());
    }

    public static void onRigApply(Context ctx) {
        handle(ctx, "Rig calibration saved.", () -> VioManager.getInstance().applyRigCalibration());
    }

    public static void onCalibrationCancel(Context ctx) {
        handle(ctx, null, () -> VioManager.getInstance().cancelCalibration());
    }

    public static void onRecordingStart(Context ctx) {
        handle(ctx, "Recording started.", () -> VioManager.getInstance().startRecording());
    }

    public static void onRecordingStop(Context ctx) {
        handle(ctx, "Recording stopped.", () -> VioManager.getInstance().stopRecording());
    }

    public static void onRecordings(Context ctx) {
        handle(
                ctx,
                null,
                () -> ctx.json(mapper.writeValueAsString(VioManager.getInstance().recordings())));
    }

    public static void onRecordingDelete(Context ctx) {
        handle(
                ctx,
                "Recording deleted.",
                () ->
                        VioManager.getInstance()
                                .deleteRecording(mapper.readTree(ctx.body()).path("name").asText()));
    }

    /** Streamed: a recording can be larger than the memory. */
    public static void onRecordingDownload(Context ctx) {
        handle(
                ctx,
                null,
                () -> {
                    var name = ctx.queryParam("name");
                    var zip = VioManager.getInstance().zipRecording(name);
                    ctx.contentType("application/zip");
                    ctx.header("Content-Disposition", "attachment; filename=\"" + name + ".zip\"");
                    zip.write(ctx.outputStream());
                });
    }

    /** The diagnostics kept on this device, all of them. */
    public static void onLogsDownload(Context ctx) {
        handle(
                ctx,
                null,
                () -> {
                    var zip = VioManager.getInstance().zipLogs();
                    ctx.contentType("application/zip");
                    ctx.header("Content-Disposition", "attachment; filename=\"vio_logs.zip\"");
                    zip.write(ctx.outputStream());
                });
    }
}
