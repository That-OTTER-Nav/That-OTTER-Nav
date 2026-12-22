/*
 * MIT License
 *
 * Copyright (c) PhotonVision
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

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

package org.photonvision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.Topic;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;
import java.util.regex.Pattern;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.photonvision.common.networktables.NTTopicSet;
import org.photonvision.common.networktables.PacketPublisher;
import org.photonvision.common.networktables.PacketSubscriber;

/**
 * NetworkTables contract between the coprocessor ({@link NTTopicSet}, what photon-core publishes
 * per camera) and the robot ({@link PhotonCamera}).
 *
 * <p>The two sides run on separate local NT instances, so each side's publishers and subscribers
 * can be listed on their own:
 *
 * <ul>
 *   <li>every topic the robot only subscribes to must be published by the coprocessor, with the
 *       same type, and vice versa (request topics), except topics listed in {@link #EXTERNAL} with
 *       the photon-core class that handles them;
 *   <li>the coprocessor's full topic list (name and type) matches {@code
 *       test-resources/golden/nt/camera_topics.json}, so a rename or type change is deliberate;
 *   <li>the C++ and Python PhotonCamera use the same topic names as Java (checked in their sources,
 *       since those clients can't run inside this JVM).
 * </ul>
 */
public class NTContractTest {
    private static final String CAMERA = "contractcam";

    /** Topics handled outside NTTopicSet in photon-core. Path is relative to /photonvision/. */
    static final Map<String, String> EXTERNAL =
            Map.of(
                    "version",
                    "published by photon-core NetworkTablesManager",
                    "ledModeState",
                    "published by photon-core HardwareManager",
                    "ledModeRequest",
                    "subscribed by photon-core HardwareManager",
                    CAMERA + "/inputSaveImgCmd",
                    "entry used by photon-core NTDataChangeListener/VisionModule",
                    CAMERA + "/outputSaveImgCmd",
                    "entry used by photon-core NTDataChangeListener/VisionModule");

    private NetworkTableInstance coproc;
    private NetworkTableInstance robot;
    private NTTopicSet topicSet;
    private PhotonCamera camera;

    @BeforeEach
    public void setup() {
        coproc = NetworkTableInstance.create();
        robot = NetworkTableInstance.create();
        topicSet = new NTTopicSet();
        topicSet.subTable = coproc.getTable("photonvision").getSubTable(CAMERA);
        topicSet.updateEntries();
        camera = new PhotonCamera(robot, CAMERA);
    }

    @AfterEach
    public void teardown() {
        camera.close();
        topicSet.removeEntries();
        coproc.close();
        robot.close();
    }

    /** name (relative to /photonvision/) to type, for topics this instance publishes. */
    static Map<String, String> published(NetworkTableInstance inst) {
        Map<String, String> m = new TreeMap<>();
        for (var t : inst.getTopics("/photonvision/")) {
            if (t.exists()) m.put(t.getName().substring("/photonvision/".length()), t.getTypeString());
        }
        return m;
    }

    /** One side's NT endpoints, read from its fields: topic name (relative) to value type. */
    record Endpoints(Map<String, String> subs, Map<String, String> pubs) {
        Set<String> all() {
            Set<String> s = new TreeSet<>(subs.keySet());
            s.addAll(pubs.keySet());
            return s;
        }
    }

    private static final Pattern NT_IFACE =
            Pattern.compile("^([A-Z][A-Za-z]*?)(Subscriber|Publisher|Entry)$");

    /**
     * Collects NT publishers/subscribers held in {@code owner}'s fields (and one level into
     * PacketPublisher/PacketSubscriber wrappers). An Entry counts as a subscriber.
     */
    static Endpoints endpoints(Object owner) throws ReflectiveOperationException {
        Map<String, String> subs = new TreeMap<>(), pubs = new TreeMap<>();
        collect(owner, subs, pubs, 0);
        return new Endpoints(subs, pubs);
    }

    private static void collect(
            Object owner, Map<String, String> subs, Map<String, String> pubs, int depth)
            throws ReflectiveOperationException {
        for (Class<?> c = owner.getClass(); c != null && c != Object.class; c = c.getSuperclass()) {
            for (Field f : c.getDeclaredFields()) {
                if (Modifier.isStatic(f.getModifiers()) || f.getType().isPrimitive()) continue;
                f.setAccessible(true);
                Object v = f.get(owner);
                if (v == null) continue;
                // Classify by the declared type: NT handle objects implement both the publisher
                // and subscriber interfaces, so instanceof can't tell them apart.
                Class<?> type = f.getType();
                var m = NT_IFACE.matcher(type.getSimpleName());
                if (type.getPackageName().equals("edu.wpi.first.networktables")
                        && m.matches()
                        && !type.getSimpleName().equals("MultiSubscriber")) { // prefix listener, no topic
                    Topic t = (Topic) type.getMethod("getTopic").invoke(v);
                    String name = t.getName().substring("/photonvision/".length());
                    if (m.group(2).equals("Publisher")) pubs.put(name, m.group(1));
                    else subs.put(name, m.group(1)); // Subscriber or Entry
                } else if (depth == 0
                        && (v instanceof PacketSubscriber<?> || v instanceof PacketPublisher<?>)) {
                    collect(v, subs, pubs, depth + 1);
                }
            }
        }
    }

    @Test
    public void robotSubscriptionsArePublishedByCoprocessor() throws ReflectiveOperationException {
        var co = endpoints(topicSet);
        var rb = endpoints(camera);
        List<String> problems = new ArrayList<>();
        for (var e : rb.subs().entrySet()) {
            String name = e.getKey();
            if (rb.pubs().containsKey(name) || EXTERNAL.containsKey(name)) continue;
            String coType = co.pubs().get(name);
            if (coType == null) problems.add(name + ": robot subscribes, coprocessor never publishes");
            else if (!coType.equals(e.getValue()))
                problems.add(name + ": robot reads " + e.getValue() + ", coprocessor writes " + coType);
        }
        assertTrue(problems.isEmpty(), String.join("\n", problems));
    }

    @Test
    public void robotRequestsAreSubscribedByCoprocessor() throws ReflectiveOperationException {
        var co = endpoints(topicSet);
        var rb = endpoints(camera);
        List<String> problems = new ArrayList<>();
        for (var e : rb.pubs().entrySet()) {
            String name = e.getKey();
            if (EXTERNAL.containsKey(name)) continue;
            String coType = co.subs().get(name);
            if (coType == null) problems.add(name + ": robot publishes, coprocessor doesn't listen");
            else if (!coType.equals(e.getValue()))
                problems.add(name + ": robot writes " + e.getValue() + ", coprocessor reads " + coType);
        }
        assertTrue(problems.isEmpty(), String.join("\n", problems));
    }

    @Test
    public void reflectionSeesBothSides() throws ReflectiveOperationException {
        // Guard: if field scanning broke, the contract tests above would pass vacuously.
        var co = endpoints(topicSet);
        var rb = endpoints(camera);
        assertEquals("Raw", co.pubs().get(CAMERA + "/rawBytes"));
        assertEquals("Raw", rb.subs().get(CAMERA + "/rawBytes"));
        assertEquals("Integer", co.subs().get(CAMERA + "/pipelineIndexRequest"));
        assertEquals("Integer", rb.pubs().get(CAMERA + "/pipelineIndexRequest"));
        assertTrue(rb.all().size() >= 12, "robot endpoints: " + rb.all());
    }

    @Test
    public void externalTopicsAreStillUsed() throws ReflectiveOperationException {
        // Keeps EXTERNAL honest: an entry the robot no longer uses should be removed.
        var rb = endpoints(camera).all();
        for (String name : EXTERNAL.keySet()) {
            assertTrue(rb.contains(name), "EXTERNAL lists " + name + " but PhotonCamera doesn't use it");
        }
    }

    static Path repoRoot() {
        Path p = Path.of(System.getProperty("user.dir")).toAbsolutePath();
        while (p != null && !Files.isDirectory(p.resolve("test-resources"))) p = p.getParent();
        if (p == null) throw new IllegalStateException("repository root not found");
        return p;
    }

    @Test
    public void coprocessorTopicsMatchGolden() throws IOException {
        var mapper = new ObjectMapper().enable(SerializationFeature.INDENT_OUTPUT);
        Map<String, String> actual = new TreeMap<>();
        published(coproc).forEach((k, v) -> actual.put(k.replace(CAMERA, "{camera}"), v));
        Path file = repoRoot().resolve("test-resources/golden/nt/camera_topics.json");
        if (Boolean.parseBoolean(System.getProperty("photonvision.updateGolden", "false"))) {
            Files.createDirectories(file.getParent());
            Files.writeString(file, mapper.writeValueAsString(actual) + "\n");
            return;
        }
        if (!Files.exists(file)) fail("Missing " + file + "; run with -PupdateGolden");
        @SuppressWarnings("unchecked")
        Map<String, String> expected = new TreeMap<>(mapper.readValue(file.toFile(), Map.class));
        assertEquals(
                expected,
                actual,
                "Coprocessor NT topics changed. Robot code in every language depends on these names; if the"
                        + " change is intended, update all PhotonCamera clients and run -PupdateGolden.");
    }

    @Test
    public void cppAndPythonClientsUseTheSameTopicNames()
            throws IOException, ReflectiveOperationException {
        String cpp =
                Files.readString(
                        repoRoot().resolve("photon-lib/src/main/native/cpp/photon/PhotonCamera.cpp"));
        String py = Files.readString(repoRoot().resolve("photon-lib/py/photonlibpy/photonCamera.py"));
        List<String> problems = new ArrayList<>();
        for (String name : endpoints(camera).all()) {
            String leaf = name.substring(name.lastIndexOf('/') + 1);
            if (!cpp.contains("\"" + leaf + "\""))
                problems.add("C++ PhotonCamera lacks \"" + leaf + "\"");
            if (!py.contains("\"" + leaf + "\""))
                problems.add("Python PhotonCamera lacks \"" + leaf + "\"");
        }
        // Intentional: a Python client has no need for a coprocessor camera's calibration.
        problems.remove("Python PhotonCamera lacks \"cameraIntrinsics\"");
        problems.remove("Python PhotonCamera lacks \"cameraDistortion\"");
        assertTrue(problems.isEmpty(), String.join("\n", problems));
    }
}
