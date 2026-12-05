package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.util.List;

/**
 * Measured gate views on the hub. A missing file does not invent profiles.
 * Version 1 used a grey paddle and is not loaded. Recapture those views as black.
 * The saved camera size and ROI have to match the live frame before an angle is used.
 */
public final class GateCalibrationStore {
    public static final String FILE_NAME = "gate_paddle_calibration.json";
    public static final int VERSION = 2;

    private static String status = "NO FILE";

    private GateCalibrationStore() {
    }

    public static String status() {
        return status;
    }

    public static synchronized GateAngleCalibration load() {
        GateAngleCalibration calibration = new GateAngleCalibration();
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!file.exists()) {
                status = "NO FILE";
                return calibration;
            }
            JSONObject root = new JSONObject(ReadWriteFile.readFile(file));
            if (rejectedGreyFile(root)) {
                status = "OLD GREY CALIBRATION, recapture black";
                return new GateAngleCalibration();
            }
            calibration.setFrame(root.optInt("width", 0), root.optInt("height", 0));
            calibration.setReferenceDeg(root.optDouble("referenceDeg", 0));
            JSONObject roi = root.optJSONObject("roi");
            if (roi != null) {
                calibration.setRoi(new GateRoi(
                        roi.optDouble("x", GateRoi.START_X),
                        roi.optDouble("y", GateRoi.START_Y),
                        roi.optDouble("w", GateRoi.START_W),
                        roi.optDouble("h", GateRoi.START_H)));
            }
            if (root.optBoolean("roiLocked", false)) {
                calibration.lockRoi();
            }
            JSONObject masks = root.optJSONObject("masks");
            if (masks != null) {
                GateMaskThresholds seed = GateMaskThresholds.starting();
                calibration.setMasks(new GateMaskThresholds(
                        masks.optDouble("redHueLowMax", seed.redHueLowMax),
                        masks.optDouble("redHueHighMin", seed.redHueHighMin),
                        masks.optDouble("redSatMin", seed.redSatMin),
                        masks.optDouble("redValMin", seed.redValMin),
                        masks.optDouble("blueHueLow", seed.blueHueLow),
                        masks.optDouble("blueHueHigh", seed.blueHueHigh),
                        masks.optDouble("blueSatMin", seed.blueSatMin),
                        masks.optDouble("blueValMin", seed.blueValMin),
                        masks.optDouble("blackSatMax", seed.blackSatMax),
                        masks.optDouble("blackValMin", seed.blackValMin),
                        masks.optDouble("blackValMax", seed.blackValMax),
                        masks.optDouble("blackContrastMin", seed.blackContrastMin)));
            }
            JSONArray background = root.optJSONArray("background");
            if (background != null && background.length() >= 3) {
                calibration.setBackground(
                        background.optInt(0), background.optInt(1), background.optInt(2));
            }
            JSONArray samples = root.optJSONArray("samples");
            if (samples != null) {
                for (int i = 0; i < samples.length(); i++) {
                    JSONObject entry = samples.optJSONObject(i);
                    if (entry == null) {
                        continue;
                    }
                    GatePaint paint = paintOf(entry.optString("paint", ""));
                    GateFeature feature = new GateFeature(
                            entry.optDouble("red", 0),
                            entry.optDouble("blue", 0),
                            entry.optDouble("black", 0),
                            entry.optDouble("cx", Double.NaN),
                            entry.optDouble("cy", Double.NaN),
                            paint,
                            entry.optDouble("coverage", 0),
                            entry.optDouble("confidence", 0),
                            false,
                            false);
                    calibration.add(new GateAngleSample(entry.optDouble("angle", 0), feature));
                }
            }
            status = "LOADED " + FILE_NAME;
        } catch (Exception exception) {
            status = "LOAD ERR: " + exception.getMessage();
            return new GateAngleCalibration();
        }
        return calibration;
    }

    public static synchronized boolean save(GateAngleCalibration calibration) {
        try {
            JSONObject root = new JSONObject();
            root.put("version", VERSION);
            root.put("width", calibration.frameWidth());
            root.put("height", calibration.frameHeight());
            root.put("referenceDeg", calibration.referenceDeg());
            root.put("roiLocked", calibration.roiLocked());
            JSONObject roi = new JSONObject();
            roi.put("x", calibration.roi().x);
            roi.put("y", calibration.roi().y);
            roi.put("w", calibration.roi().w);
            roi.put("h", calibration.roi().h);
            root.put("roi", roi);
            GateMaskThresholds masks = calibration.masks();
            JSONObject maskJson = new JSONObject();
            maskJson.put("redHueLowMax", masks.redHueLowMax);
            maskJson.put("redHueHighMin", masks.redHueHighMin);
            maskJson.put("redSatMin", masks.redSatMin);
            maskJson.put("redValMin", masks.redValMin);
            maskJson.put("blueHueLow", masks.blueHueLow);
            maskJson.put("blueHueHigh", masks.blueHueHigh);
            maskJson.put("blueSatMin", masks.blueSatMin);
            maskJson.put("blueValMin", masks.blueValMin);
            maskJson.put("blackSatMax", masks.blackSatMax);
            maskJson.put("blackValMin", masks.blackValMin);
            maskJson.put("blackValMax", masks.blackValMax);
            maskJson.put("blackContrastMin", masks.blackContrastMin);
            root.put("masks", maskJson);
            int[] background = calibration.background();
            if (background != null) {
                JSONArray stored = new JSONArray();
                stored.put(background[0]);
                stored.put(background[1]);
                stored.put(background[2]);
                root.put("background", stored);
            }
            JSONArray samples = new JSONArray();
            List<GateAngleSample> labeled = calibration.samples();
            for (int i = 0; i < labeled.size(); i++) {
                GateAngleSample sample = labeled.get(i);
                JSONObject entry = new JSONObject();
                entry.put("angle", sample.angleDeg);
                entry.put("red", sample.feature.redArea);
                entry.put("blue", sample.feature.blueArea);
                entry.put("black", sample.feature.blackArea);
                entry.put("cx", sample.feature.centroidX);
                entry.put("cy", sample.feature.centroidY);
                entry.put("paint", sample.feature.dominant.name());
                entry.put("coverage", sample.feature.coverage);
                entry.put("confidence", sample.feature.confidence);
                samples.put(entry);
            }
            root.put("samples", samples);
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            ReadWriteFile.writeFile(file, root.toString(2));
            status = "SAVED " + FILE_NAME;
            return true;
        } catch (Exception exception) {
            status = "SAVE ERR: " + exception.getMessage();
            return false;
        }
    }

    private static GatePaint paintOf(String name) {
        if ("RED".equals(name)) {
            return GatePaint.RED;
        }
        if ("BLUE".equals(name)) {
            return GatePaint.BLUE;
        }
        if ("BLACK".equals(name)) {
            return GatePaint.BLACK;
        }
        return null;
    }

    /** Grey files and anything that still names that paddle are not black profiles. */
    private static boolean rejectedGreyFile(JSONObject root) {
        if (root.optInt("version", 0) != VERSION) {
            return true;
        }
        String text = root.toString();
        return text.contains("GREY") || text.contains("grey");
    }
}
