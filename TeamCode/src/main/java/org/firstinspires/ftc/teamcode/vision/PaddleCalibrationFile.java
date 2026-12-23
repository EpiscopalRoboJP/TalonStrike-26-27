package org.firstinspires.ftc.teamcode.vision;

import android.content.Context;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;

/**
 * Reads the paddle calibration shipped in assets. The laptop tuner writes
 * that file from vision/paddle_calibrate.py.
 */
public final class PaddleCalibrationFile {
    public static final String ASSET_NAME = "paddle_calibration.json";

    private PaddleCalibrationFile() {
    }

    public static PaddleCalibration load(Context context) throws IOException, JSONException {
        InputStream input = context.getAssets().open(ASSET_NAME);
        try {
            return parse(readAll(input));
        } finally {
            input.close();
        }
    }

    public static PaddleCalibration parse(String json) throws JSONException {
        JSONObject root = new JSONObject(json);
        PaddleCalibration cal = PaddleCalibration.baseline();
        JSONObject roi = root.optJSONObject("roi");
        if (roi != null) {
            cal.roiX = roi.optDouble("x", cal.roiX);
            cal.roiY = roi.optDouble("y", cal.roiY);
            cal.roiW = roi.optDouble("w", cal.roiW);
            cal.roiH = roi.optDouble("h", cal.roiH);
        }
        readRed(root.optJSONObject("red"), cal);
        readBlue(root.optJSONObject("blue"), cal);
        readBlack(root.optJSONObject("black"), cal);
        JSONObject scales = root.optJSONObject("scales");
        if (scales != null) {
            cal.scaleRed = scales.optDouble("red", cal.scaleRed);
            cal.scaleBlack = scales.optDouble("black", cal.scaleBlack);
            cal.scaleBlue = scales.optDouble("blue", cal.scaleBlue);
        }
        cal.presence = root.optDouble("presence", cal.presence);
        cal.minTotal = root.optDouble("min_total", cal.minTotal);
        String axis = root.optString("balance_axis", cal.balanceAxis);
        cal.balanceAxis = "x".equals(axis) ? "x" : "y";
        cal.balanceSign = root.optInt("balance_sign", cal.balanceSign) >= 0 ? 1 : -1;
        cal.centroidDeadzone = root.optDouble("centroid_deadzone", cal.centroidDeadzone);
        cal.refTop = root.optDouble("ref_top", cal.refTop);
        cal.refBottom = root.optDouble("ref_bottom", cal.refBottom);
        cal.refHeight = root.optDouble("ref_height", cal.refHeight);
        cal.keystoneDeadzone = root.optDouble("keystone_deadzone", cal.keystoneDeadzone);
        cal.perspectiveSign = root.optInt("perspective_sign", cal.perspectiveSign) >= 0 ? 1 : -1;
        readNeutral(root.optJSONObject("balance_neutral_x"), cal, true);
        readNeutral(root.optJSONObject("balance_neutral_y"), cal, false);
        cal.samples.clear();
        JSONArray samples = root.optJSONArray("samples");
        if (samples != null) {
            for (int i = 0; i < samples.length(); i++) {
                JSONObject entry = samples.getJSONObject(i);
                PaddleCalibration.Sample sample = new PaddleCalibration.Sample();
                sample.angle = entry.getDouble("angle");
                sample.geometric = entry.getDouble("geometric");
                sample.red = entry.getDouble("red");
                sample.black = entry.getDouble("black");
                sample.blue = entry.getDouble("blue");
                sample.balanceRed = entry.optDouble("balance_red", 0.0);
                sample.balanceBlack = entry.optDouble("balance_black", 0.0);
                sample.balanceBlue = entry.optDouble("balance_blue", 0.0);
                cal.samples.add(sample);
            }
        }
        return cal;
    }

    private static void readRed(JSONObject red, PaddleCalibration cal) {
        if (red == null) {
            return;
        }
        cal.redHLowMax = red.optInt("h_low_max", cal.redHLowMax);
        cal.redHHighMin = red.optInt("h_high_min", cal.redHHighMin);
        cal.redSMin = red.optInt("s_min", cal.redSMin);
        cal.redVMin = red.optInt("v_min", cal.redVMin);
    }

    private static void readBlue(JSONObject blue, PaddleCalibration cal) {
        if (blue == null) {
            return;
        }
        cal.blueHLow = blue.optInt("h_low", cal.blueHLow);
        cal.blueHHigh = blue.optInt("h_high", cal.blueHHigh);
        cal.blueSMin = blue.optInt("s_min", cal.blueSMin);
        cal.blueVMin = blue.optInt("v_min", cal.blueVMin);
    }

    private static void readBlack(JSONObject black, PaddleCalibration cal) {
        if (black == null) {
            return;
        }
        cal.blackSMax = black.optInt("s_max", cal.blackSMax);
        cal.blackVMin = black.optInt("v_min", cal.blackVMin);
        cal.blackVMax = black.optInt("v_max", cal.blackVMax);
    }

    private static void readNeutral(JSONObject raw, PaddleCalibration cal, boolean horizontal) {
        if (raw == null) {
            return;
        }
        if (horizontal) {
            cal.neutralXRed = raw.optDouble("red", cal.neutralXRed);
            cal.neutralXBlack = raw.optDouble("black", cal.neutralXBlack);
            cal.neutralXBlue = raw.optDouble("blue", cal.neutralXBlue);
        } else {
            cal.neutralYRed = raw.optDouble("red", cal.neutralYRed);
            cal.neutralYBlack = raw.optDouble("black", cal.neutralYBlack);
            cal.neutralYBlue = raw.optDouble("blue", cal.neutralYBlue);
        }
    }

    private static String readAll(InputStream input) throws IOException {
        ByteArrayOutputStream output = new ByteArrayOutputStream();
        byte[] buffer = new byte[4096];
        int count;
        while ((count = input.read(buffer)) >= 0) {
            output.write(buffer, 0, count);
        }
        return new String(output.toByteArray(), StandardCharsets.UTF_8);
    }
}
