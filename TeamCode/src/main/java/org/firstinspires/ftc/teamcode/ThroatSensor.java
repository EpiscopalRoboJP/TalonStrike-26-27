package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.SwitchableLight;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Optional REV Color Sensor V3 named sensor_color, used as a throat detector.
 * Missing hardware returns null from {@link #openIfConfigured}. Match code must
 * keep running in that case. The distance threshold is an unmeasured default.
 */
public final class ThroatSensor {
    public enum Reading {
        PRESENT,
        ABSENT,
        UNAVAILABLE
    }

    private final DistanceSensor distance;
    private Reading stable = Reading.ABSENT;
    private Reading pending = Reading.ABSENT;
    private int pendingCount;

    private ThroatSensor(DistanceSensor distance) {
        this.distance = distance;
    }

    public static ThroatSensor openIfConfigured(HardwareMap hardwareMap) {
        NormalizedColorSensor color;
        try {
            color = hardwareMap.get(NormalizedColorSensor.class, "sensor_color");
        } catch (RuntimeException exception) {
            return null;
        }
        if (!(color instanceof DistanceSensor)) {
            return null;
        }
        if (color instanceof SwitchableLight) {
            ((SwitchableLight) color).enableLight(true);
        }
        return new ThroatSensor((DistanceSensor) color);
    }

    public Reading read() {
        double inches;
        try {
            inches = distance.getDistance(DistanceUnit.INCH);
        } catch (RuntimeException exception) {
            stable = Reading.UNAVAILABLE;
            return stable;
        }
        Reading sample = ballPresent(inches) ? Reading.PRESENT : Reading.ABSENT;
        if (sample != pending) {
            pending = sample;
            pendingCount = 1;
        } else {
            pendingCount++;
        }
        int need = BiobuzzMechanisms.THROAT_DEBOUNCE_READS;
        if (need < 1) {
            need = 1;
        }
        if (pendingCount >= need) {
            stable = pending;
        }
        return stable;
    }

    private static boolean ballPresent(double inches) {
        if (Double.isNaN(inches) || inches == DistanceSensor.distanceOutOfRange) {
            return false;
        }
        return inches <= BiobuzzMechanisms.THROAT_BALL_MAX_INCHES;
    }
}
