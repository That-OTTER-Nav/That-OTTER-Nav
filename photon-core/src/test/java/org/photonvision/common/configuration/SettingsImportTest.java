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

package org.photonvision.common.configuration;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.photonvision.common.LoadJNI;
import org.photonvision.common.hardware.compute.ComputeManager;
import org.photonvision.common.util.TestUtils;
import org.photonvision.common.util.file.JacksonUtils;
import org.zeroturnaround.zip.ZipUtil;

/** Importing a settings zip on a device that runs our image. */
public class SettingsImportTest {
    private static final String COMPUTE = "{\"vioCores\": \"big\", \"backgroundCores\": \"little\"}";

    @TempDir private Path tmpDir;
    private Path device;

    @BeforeAll
    public static void init() {
        LoadJNI.loadLibraries();
    }

    @BeforeEach
    public void setUpDevice() throws IOException {
        device = tmpDir.resolve("device");
        Files.createDirectories(device);
        Files.writeString(device.resolve(ComputeManager.CONFIG_FILE), COMPUTE);
    }

    private File exportedWith(String hostname) {
        var folder = tmpDir.resolve("exported");
        var provider = new SqlConfigProvider(folder);
        provider.load();
        var network = provider.getConfig().getNetworkConfig();
        network.hostname = hostname;
        network.ntServerAddress = "4967";
        network.staticIp = "10.49.67.11";
        assertTrue(provider.saveToDisk());
        var zip = tmpDir.resolve("settings.zip").toFile();
        ZipUtil.pack(folder.toFile(), zip);
        return zip;
    }

    private NetworkConfig networkOnDevice() {
        var provider = new SqlConfigProvider(device);
        provider.load();
        return provider.getConfig().getNetworkConfig();
    }

    @Test
    public void photonVisionsDefaultHostnameBecomesOurs() {
        assertTrue(ConfigManager.saveUploadedSettingsZip(exportedWith("photonvision"), device));

        var network = networkOnDevice();
        assertEquals("thatotternav", network.hostname);
        assertEquals("4967", network.ntServerAddress);
        assertEquals("10.49.67.11", network.staticIp);
    }

    @Test
    public void aChosenHostnameStays() {
        assertTrue(ConfigManager.saveUploadedSettingsZip(exportedWith("photonvision-front"), device));

        assertEquals("photonvision-front", networkOnDevice().hostname);
    }

    @Test
    public void theDevicesCoreAssignmentStays() throws IOException {
        assertTrue(ConfigManager.saveUploadedSettingsZip(exportedWith("photonvision"), device));

        assertEquals(COMPUTE, Files.readString(device.resolve(ComputeManager.CONFIG_FILE)));
    }

    @Test
    public void nothingOfAnEarlierImportComesBack() throws IOException {
        var first = tmpDir.resolve("first");
        Files.createDirectories(first);
        Files.writeString(first.resolve("left-over.txt"), "old");
        var firstZip = tmpDir.resolve("first.zip").toFile();
        ZipUtil.pack(first.toFile(), firstZip);
        assertTrue(ConfigManager.saveUploadedSettingsZip(firstZip, device));

        assertTrue(ConfigManager.saveUploadedSettingsZip(exportedWith("photonvision"), device));

        assertFalse(Files.exists(device.resolve("left-over.txt")));
    }

    @Test
    public void realPhotonVisionSettingsImport() {
        for (String name : new String[] {"photonvision_config_from_v2024.3.1", "2025.3.1-old-nnmm"}) {
            var folder = TestUtils.getConfigDirectoriesPath(false).resolve(name);
            var zip = tmpDir.resolve(name + ".zip").toFile();
            ZipUtil.pack(folder.toFile(), zip);

            assertTrue(ConfigManager.saveUploadedSettingsZip(zip, device), name);

            var provider = new SqlConfigProvider(device);
            provider.load();
            assertFalse(provider.getConfig().getCameraConfigurations().isEmpty(), name);
            assertEquals("thatotternav", provider.getConfig().getNetworkConfig().hostname, name);
        }
    }

    @Test
    public void anUploadedNetworkFileWithPhotonVisionsHostnameBecomesOurs() throws IOException {
        var network = new NetworkConfig();
        network.hostname = "photonvision";
        var file = tmpDir.resolve("networkConfig.json");
        JacksonUtils.serialize(file, network);

        var provider = new SqlConfigProvider(device);
        provider.load();
        assertTrue(provider.saveUploadedNetworkConfig(file));

        assertEquals("thatotternav", networkOnDevice().hostname);
    }
}
