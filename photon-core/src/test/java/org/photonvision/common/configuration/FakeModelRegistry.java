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

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.opencv.core.Mat;
import org.photonvision.common.configuration.NeuralNetworkModelManager.Family;
import org.photonvision.common.configuration.NeuralNetworkModelsSettings.ModelProperties;
import org.photonvision.vision.objects.Model;
import org.photonvision.vision.objects.ObjectDetector;
import org.photonvision.vision.pipe.impl.NeuralNetworkPipeResult;

/**
 * Test-only: installs a scripted object-detection model as the model manager's default, so the
 * object-detection pipeline's post-processing (filtering, sorting, target math) can run on x86
 * without an NPU. Lives in this package to reach the manager's package-private fields.
 */
public final class FakeModelRegistry {
    private FakeModelRegistry() {}

    /** A detector that returns whatever detections the test sets, and records the thresholds. */
    public static final class FakeModel implements Model, ObjectDetector {
        private final List<String> labels;
        public volatile List<NeuralNetworkPipeResult> detections = List.of();
        public volatile double lastNmsThresh = Double.NaN;
        public volatile double lastBoxThresh = Double.NaN;
        public volatile int detectCalls = 0;

        public FakeModel(List<String> labels) {
            this.labels = labels;
        }

        @Override
        public ObjectDetector load() {
            return this;
        }

        @Override
        public String getUID() {
            return "fake-model";
        }

        @Override
        public String getNickname() {
            return "Fake";
        }

        @Override
        public Family getFamily() {
            return Family.RKNN;
        }

        @Override
        public ModelProperties getProperties() {
            return null;
        }

        @Override
        public Model getModel() {
            return this;
        }

        @Override
        public List<String> getClasses() {
            return labels;
        }

        @Override
        public List<NeuralNetworkPipeResult> detect(Mat in, double nmsThresh, double boxThresh) {
            lastNmsThresh = nmsThresh;
            lastBoxThresh = boxThresh;
            detectCalls++;
            return new ArrayList<>(detections);
        }

        @Override
        public void release() {}
    }

    private static List<Family> savedBackends;
    private static Map<Family, ArrayList<Model>> savedModels;

    /** Makes {@code model} the manager's default model. Call {@link #uninstall()} afterwards. */
    public static void install(FakeModel model) {
        var mgr = NeuralNetworkModelManager.getInstance();
        savedBackends = new ArrayList<>(mgr.supportedBackends);
        savedModels = mgr.models == null ? null : new HashMap<>(mgr.models);
        mgr.supportedBackends.clear();
        mgr.supportedBackends.add(Family.RKNN);
        if (mgr.models == null) mgr.models = new HashMap<>();
        mgr.models.put(Family.RKNN, new ArrayList<>(List.of(model)));
    }

    public static void uninstall() {
        var mgr = NeuralNetworkModelManager.getInstance();
        mgr.supportedBackends.clear();
        if (savedBackends != null) mgr.supportedBackends.addAll(savedBackends);
        mgr.models = savedModels;
    }
}
