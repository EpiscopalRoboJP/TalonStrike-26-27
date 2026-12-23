package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONObject;

import java.io.File;

/**
 * Hub copy of the bench-only gate servo mapping. The OpMode saves it when the
 * operator sets zero or flips direction so the same mapping survives a restart.
 */
public final class GateServoStore {
    public static final String FILE_NAME = "gate_servo_axis.json";

    private static String status = "DEFAULTS";

    private GateServoStore() {
    }

    public static String status() {
        return status;
    }

    public static synchronized GateServoAxis.Config load() {
        GateServoAxis.Config defaults = new GateServoAxis.Config();
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!file.exists()) {
                status = "DEFAULTS";
                return defaults;
            }
            JSONObject root = new JSONObject(ReadWriteFile.readFile(file));
            GateServoAxis.Config loaded = new GateServoAxis.Config(
                    root.optDouble("zero_position", defaults.zeroPosition),
                    root.optDouble("degrees_per_unit", defaults.degreesPerUnit),
                    root.optInt("direction", defaults.direction),
                    root.optDouble("min_position", defaults.minPosition),
                    root.optDouble("max_position", defaults.maxPosition));
            status = "LOADED " + FILE_NAME;
            return GateServoAxis.sanitize(loaded);
        } catch (Exception exception) {
            status = "LOAD ERR: " + exception.getMessage();
            return defaults;
        }
    }

    public static synchronized boolean save(GateServoAxis.Config config) {
        try {
            GateServoAxis.Config safe = GateServoAxis.sanitize(config);
            JSONObject root = new JSONObject();
            root.put("version", 1);
            root.put("zero_position", safe.zeroPosition);
            root.put("degrees_per_unit", safe.degreesPerUnit);
            root.put("direction", safe.direction);
            root.put("min_position", safe.minPosition);
            root.put("max_position", safe.maxPosition);
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            ReadWriteFile.writeFile(file, root.toString(2));
            status = "SAVED " + FILE_NAME;
            return true;
        } catch (Exception exception) {
            status = "SAVE ERR: " + exception.getMessage();
            return false;
        }
    }
}
