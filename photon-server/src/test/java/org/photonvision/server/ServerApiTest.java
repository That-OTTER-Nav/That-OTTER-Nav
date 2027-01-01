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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.fasterxml.jackson.databind.ObjectMapper;
import io.javalin.Javalin;
import java.awt.image.BufferedImage;
import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.net.ServerSocket;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.zip.ZipInputStream;
import javax.imageio.ImageIO;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.photonvision.common.configuration.ConfigManager;
import org.photonvision.common.configuration.TestConfigManagers;

/**
 * HTTP API tests against the real Javalin server on a free local port, with the config in a
 * temporary folder.
 *
 * <p>Only status, export and request-validation paths are exercised: every successful upload ends
 * in {@code restartProgram()}, which calls {@code System.exit(0)} off Linux and would kill the test
 * JVM.
 */
public class ServerApiTest {
    @TempDir static Path configDir;
    private static int port;
    private static final HttpClient HTTP = HttpClient.newHttpClient();

    @BeforeAll
    public static void start() throws IOException {
        TestConfigManagers.useTemporaryFolder(configDir);
        try (var s = new ServerSocket(0)) {
            port = s.getLocalPort();
        }
        Server.initialize(port);
    }

    @AfterAll
    public static void stop() throws ReflectiveOperationException {
        var f = Server.class.getDeclaredField("app");
        f.setAccessible(true);
        ((Javalin) f.get(null)).stop();
    }

    private static URI uri(String path) {
        return URI.create("http://127.0.0.1:" + port + path);
    }

    private static HttpResponse<byte[]> get(String path) throws Exception {
        return HTTP.send(
                HttpRequest.newBuilder(uri(path)).GET().build(), HttpResponse.BodyHandlers.ofByteArray());
    }

    private static HttpResponse<String> post(String path, String contentType, byte[] body)
            throws Exception {
        return HTTP.send(
                HttpRequest.newBuilder(uri(path))
                        .header("Content-Type", contentType)
                        .POST(HttpRequest.BodyPublishers.ofByteArray(body))
                        .build(),
                HttpResponse.BodyHandlers.ofString());
    }

    /** A multipart/form-data body with one file part. */
    private static HttpResponse<String> upload(
            String path, String field, String filename, byte[] content) throws Exception {
        String boundary = "----photonvisiontest";
        var out = new ByteArrayOutputStream();
        out.write(
                ("--"
                                + boundary
                                + "\r\nContent-Disposition: form-data; name=\""
                                + field
                                + "\"; filename=\""
                                + filename
                                + "\"\r\nContent-Type: application/octet-stream\r\n\r\n")
                        .getBytes(StandardCharsets.UTF_8));
        out.write(content);
        out.write(("\r\n--" + boundary + "--\r\n").getBytes(StandardCharsets.UTF_8));
        return post(path, "multipart/form-data; boundary=" + boundary, out.toByteArray());
    }

    @Test
    public void statusEndpoint() throws Exception {
        var r = get("/api/status");
        assertEquals(200, r.statusCode());
        assertEquals("not dead yet", new String(r.body(), StandardCharsets.UTF_8));
    }

    @Test
    public void settingsExportIsAZipOfTheConfig() throws Exception {
        var r = get("/api/settings/photonvision_config.zip");
        assertEquals(200, r.statusCode());
        assertEquals("application/zip", r.headers().firstValue("Content-Type").orElse(""));
        List<String> entries = new ArrayList<>();
        try (var zip = new ZipInputStream(new ByteArrayInputStream(r.body()))) {
            for (var e = zip.getNextEntry(); e != null; e = zip.getNextEntry()) entries.add(e.getName());
        }
        assertTrue(
                entries.stream().anyMatch(n -> n.endsWith(".sqlite")),
                "config database in export: " + entries);
    }

    @Test
    public void settingsImportValidatesTheUpload() throws Exception {
        var noFile = upload("/api/settings", "other", "x.zip", new byte[] {1, 2, 3});
        assertEquals(400, noFile.statusCode(), noFile.body());
        assertTrue(noFile.body().contains("'data'"), noFile.body());

        var wrongType =
                upload("/api/settings", "data", "settings.txt", "hello".getBytes(StandardCharsets.UTF_8));
        assertEquals(400, wrongType.statusCode(), wrongType.body());
        assertTrue(wrongType.body().contains("zip"), wrongType.body());
    }

    @Test
    public void fieldLayoutUploadValidates() throws Exception {
        var noFile =
                upload(
                        "/api/settings/aprilTagFieldLayout",
                        "other",
                        "f.json",
                        "{}".getBytes(StandardCharsets.UTF_8));
        assertEquals(400, noFile.statusCode());
        var wrongType =
                upload("/api/settings/aprilTagFieldLayout", "data", "f.zip", new byte[] {0x50, 0x4b});
        assertEquals(400, wrongType.statusCode());
        assertTrue(wrongType.body().contains("json"), wrongType.body());
    }

    @Test
    public void hardwareUploadsValidate() throws Exception {
        for (String path :
                List.of(
                        "/api/settings/hardwareConfig",
                        "/api/settings/hardwareSettings",
                        "/api/settings/networkConfig")) {
            var noFile = upload(path, "other", "x.json", "{}".getBytes(StandardCharsets.UTF_8));
            assertEquals(400, noFile.statusCode(), path + ": " + noFile.body());
        }
    }

    /** A wrong file must be turned down, and not take the place of what is there. */
    @Test
    public void uploadsOfTheWrongTypeAreTurnedDown() throws Exception {
        byte[] content = "{}".getBytes(StandardCharsets.UTF_8);
        for (String path :
                List.of(
                        "/api/settings/hardwareConfig",
                        "/api/settings/hardwareSettings",
                        "/api/settings/networkConfig")) {
            var r = upload(path, "data", "x.txt", content);
            assertEquals(400, r.statusCode(), path + ": " + r.body());
            assertTrue(r.body().contains("json"), path + ": " + r.body());
        }

        var models = upload("/api/objectdetection/bulkimport", "data", "models.txt", content);
        assertEquals(400, models.statusCode(), models.body());
        assertTrue(models.body().contains("zip"), models.body());
        var noModels = upload("/api/objectdetection/bulkimport", "other", "models.zip", content);
        assertEquals(400, noModels.statusCode(), noModels.body());
    }

    /** Only the two refusals: a jar that is accepted replaces the program and restarts it. */
    @Test
    public void offlineUpdateOnlyTakesAJar() throws Exception {
        byte[] content = {0x50, 0x4b};
        var noFile = upload("/api/utils/offlineUpdate", "data", "new.jar", content);
        assertEquals(400, noFile.statusCode(), noFile.body());
        assertTrue(noFile.body().contains("'jarData'"), noFile.body());
        var wrongType = upload("/api/utils/offlineUpdate", "jarData", "new.zip", content);
        assertEquals(400, wrongType.statusCode(), wrongType.body());
        assertTrue(wrongType.body().contains("jar"), wrongType.body());
    }

    @Test
    public void modelRequestsNeedAModelThatIsThere() throws Exception {
        for (String path : List.of("/api/objectdetection/delete", "/api/objectdetection/rename")) {
            var none = post(path, "application/json", "{}".getBytes(StandardCharsets.UTF_8));
            assertEquals(400, none.statusCode(), path + ": " + none.body());
            assertTrue(none.body().contains("malformed"), path + ": " + none.body());

            var missing = configDir.resolve("models").resolve("missing.rknn").toUri();
            var gone =
                    post(
                            path,
                            "application/json",
                            ("{\"modelPath\":\"" + missing + "\",\"newName\":\"x\"}")
                                    .getBytes(StandardCharsets.UTF_8));
            assertEquals(400, gone.statusCode(), path + ": " + gone.body());
            assertTrue(gone.body().contains("does not exist"), path + ": " + gone.body());
        }
    }

    @Test
    public void savedImagesComeWithTheirCameraAndName() throws Exception {
        var folder = ConfigManager.getInstance().getImageSavePath().resolve("front-camera");
        Files.createDirectories(folder);
        var image = new BufferedImage(8, 6, BufferedImage.TYPE_INT_RGB);
        assertTrue(ImageIO.write(image, "png", folder.resolve("match1.png").toFile()));

        var r = get("/api/utils/getImageSnapshots");

        assertEquals(200, r.statusCode());
        var snapshots = new ObjectMapper().readTree(r.body());
        assertEquals(1, snapshots.size());
        assertEquals("front-camera", snapshots.get(0).get("cameraUniqueName").asText());
        assertEquals("match1.png", snapshots.get(0).get("snapshotName").asText());
        var sent =
                ImageIO.read(new ByteArrayInputStream(snapshots.get(0).get("snapshotData").binaryValue()));
        assertEquals(8, sent.getWidth());
        assertEquals(6, sent.getHeight());
    }

    @Test
    public void unknownCameraRequests() throws Exception {
        // Calibration lookup for a camera that doesn't exist: 404.
        var cal = get("/api/settings/camera/getCalibration?cameraUniqueName=nope&width=640&height=480");
        assertEquals(404, cal.statusCode());

        // Renaming an unknown camera reports an error (today 500, from a null module; see baseline).
        var rename =
                post(
                        "/api/settings/camera/setNickname",
                        "application/json",
                        "{\"name\":\"x\",\"cameraUniqueName\":\"nope\"}".getBytes(StandardCharsets.UTF_8));
        assertTrue(rename.statusCode() >= 400, "rename unknown camera: " + rename.statusCode());

        var badJson =
                post(
                        "/api/settings/camera/setNickname",
                        "application/json",
                        "{not json".getBytes(StandardCharsets.UTF_8));
        assertEquals(400, badJson.statusCode());
    }

    @Test
    public void unknownRouteIs404AndCorsIsOpen() throws Exception {
        assertEquals(404, get("/api/does-not-exist").statusCode());
        var r =
                HTTP.send(
                        HttpRequest.newBuilder(uri("/api/status"))
                                .header("Origin", "http://example.test")
                                .GET()
                                .build(),
                        HttpResponse.BodyHandlers.ofString());
        assertTrue(r.headers().firstValue("Access-Control-Allow-Origin").isPresent(), "CORS header");
    }
}
