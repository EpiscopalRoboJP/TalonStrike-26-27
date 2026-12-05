package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Intake, gate, and pollen flywheel shared by BiobuzzTeleop and the autonomous modes.
 * FTC Dashboard edits here are what both modes run. AutoTuningStore persists them.
 */
@Config
public final class BiobuzzMechanisms {
    private BiobuzzMechanisms() {
    }

    public static final double GATE_POWER = 0.5;
    public static final double JAVELIN_POWER = 1.0;
    public static final double MOVE_COMMAND = 0.02;

    public static final double LAUNCHER_READY_FRACTION = 0.97;
    public static final double LAUNCHER_MOVE_TICKS_PER_SEC = 40.0;
    public static final double LAUNCHER_MIN_TICKS_PER_SEC = 100.0;
    public static final double LAUNCHER_SPEED_HOLD = 0.92;
    public static final long LAUNCHER_SETTLE_MS = 150;

    public static final double FLYWHEEL_VOLTAGE_HIGH = 13.0;
    public static final double FLYWHEEL_VOLTAGE_MID = 12.6;
    public static final double FLYWHEEL_VOLTAGE_LOW = 12.3;

    public static double FLYWHEEL_POWER_MOD = 0.0;
    public static double FLYWHEEL_POWER_HIGH = 0.55;
    public static double FLYWHEEL_POWER_MID = 0.60;
    public static double FLYWHEEL_POWER_LOW = 0.65;

    public static double INTAKE_FEED_POWER = -1.0;

    public static double SHOOT_CUTOFF_SECONDS = 24.0;
    public static double SWEEP_CUTOFF_SECONDS = 16.0;
    public static double BUMP_BACK_POWER = 0.28;
    public static double JOSTLE_POWER = 0.22;

    // How long the gate runs backward on an alternating tick. Just a nudge to
    // break a jam, not a full pulse.
    public static double GATE_REVERSE_SECONDS = 0.10;

    /**
     * Cycle planning deadline. The promotion target is a finish by 28 seconds.
     * This is not a measured cycle time. The match period is still 30 seconds.
     */
    public static double AUTO_PLAN_DEADLINE_SECONDS = 28.0;

    /**
     * Extra seconds required beyond the next action and the park time.
     * Starting planning margin, not a measured delay.
     */
    public static double TIME_BUFFER_SECONDS = 1.5;

    /**
     * Stopwatch seconds for the clearance park from each cycle exit.
     * Leave these negative until a robot run fills them in.
     * Negative means not measured. Cycle budgets at least the live-route sketch.
     */
    public static double MEASURED_PARK_FROM_SHOT_SECONDS = -1.0;
    public static double MEASURED_PARK_FROM_GARDEN_SECONDS = -1.0;
    public static double MEASURED_PARK_FROM_RETURN_SECONDS = -1.0;
    public static double MEASURED_PARK_FROM_AIM_SECONDS = -1.0;

    /**
     * Launcher encoder ticks per second that scores in the upward cell.
     * 0 means no shot speed has been entered. The fast feed then uses the
     * existing peak-hold tracker and telemetry says UNCALIBRATED.
     * Copy a stable value from the Launcher Velocity Check OpMode. Do not guess.
     */
    public static double LAUNCHER_TARGET_TICKS_PER_SEC = 0.0;

    /**
     * Half-width of the ready band, as a fraction of the target.
     * Starting window, not a measurement. Used only when the target is above 0.
     */
    public static double LAUNCHER_TARGET_BAND = 0.08;

    /** Pause after a ball leaves the throat. Starting default, not a measured recovery. */
    public static double FEED_RECOVERY_SECONDS = 0.20;

    /**
     * How long one forward pulse waits for a throat exit.
     * Starting default, not a measured jam time.
     */
    public static double FEED_JAM_WINDOW_SECONDS = 0.45;

    /**
     * Forward pulse used only when sensor_color is absent.
     * That mode cannot see a jam, so it does not reverse.
     */
    public static double FEED_PULSE_SECONDS = 0.25;

    /**
     * Planning budget for four feeds after the wheel is ready.
     * The upgrade plan's initial target, not a measured feed time.
     */
    public static double FOUR_BALL_FEED_BUDGET_SECONDS = 4.0;

    /**
     * Throat distance at or below this counts as a ball.
     * UNMEASURED. Set it from Color Sensor Test between the empty reading
     * and the ball reading.
     */
    public static double THROAT_BALL_MAX_INCHES = 1.5;

    public static int THROAT_DEBOUNCE_READS = 2;

    /** Bound on a feed pause while a tip is in progress. Starting default. */
    public static double TIP_PAUSE_SECONDS = 0.75;

    /**
     * Staged preloads at auto start. Match setup is 4 pollen.
     * This is not a count from the throat sensor.
     */
    public static int PRELOAD_COUNT = 4;

    /** Robot switch for the blue cycle. Default red. Blue has not been field-verified. */
    public static boolean BLUE_SIDE = false;

    /**
     * Stopwatch floors for entering Garden pickups and returning to the second shot.
     * Negative means not measured. The cycle still sketches the actual route.
     */
    public static double MEASURED_GARDEN_SECONDS = -1.0;
    public static double MEASURED_RETURN_SECONDS = -1.0;

    /**
     * Stopwatch seconds for one fast feed after the wheel is ready.
     * Negative means not measured. The cycle then uses FOUR_BALL_FEED_BUDGET_SECONDS.
     */
    public static double MEASURED_FEED_SECONDS = -1.0;

    /**
     * Sign applied to AprilTag bearing before it becomes a heading nudge.
     * -1 is the uncalibrated starting assumption (positive bearing turns clockwise).
     * Flip it on the field if the robot turns the wrong way. Do not treat it as tuned.
     */
    public static double AIM_BEARING_SIGN = -1.0;

    /** Largest heading nudge the camera may add, in degrees. Starting limit. */
    public static double MAX_AIM_CORRECTION_DEG = 8.0;

    /**
     * |roll| below this is treated as a stable upward cell.
     * From this up to 90 degrees is treated as a tip in progress.
     * 90 and above is the downward cell and is ignored.
     * Starting heuristic, not a measured tip angle.
     */
    public static double TIP_ROLL_DEGREES = 45.0;

    /** Ignore a cluster below this percent of tags. Starting filter, not a calibration. */
    public static int MIN_CLUSTER_PERCENT = 50;

    /**
     * If the throat stays blocked this long during the garden pass, the count is
     * uncertain and the pass stops. Starting default, not a measured jam time.
     */
    public static double GARDEN_STUCK_SECONDS = 0.40;

    /**
     * Experimental camera indexing for the three gate paddles. Stays false until
     * Gate Paddle Bench has been run on this robot. There is no measured angle
     * error. Turning it on also stops Cycle from opening AprilTags on Webcam 1,
     * because that camera watches the balls and the gate and the hub allows one
     * portal per camera. Hive aim then uses Webcam 2.
     */
    public static boolean GATE_CAMERA_INDEX_ENABLED = false;

    /** How long a stationary frame may arrive before a pocket command. The gate stays stopped. */
    public static double GATE_CAMERA_SETTLE_SECONDS = 0.30;

    /**
     * Bound on one camera-indexed pocket. Not a measured sector time.
     * Hitting it stops the gate. The feed does not switch to a timed pulse.
     */
    public static double GATE_CAMERA_TIMEOUT_SECONDS = 1.50;

    /** Consecutive known views of the next paddle before the bench or feed stops. */
    public static int GATE_CAMERA_DEBOUNCE_READS = 3;

    /**
     * Forward power while a camera index is explicitly enabled.
     * Starting low speed, not a measured feed speed.
     */
    public static double GATE_CAMERA_INDEX_POWER = 0.20;

    /** Bench OpMode only. Starting low speed, not a measured stop point. */
    public static double GATE_BENCH_POWER = 0.20;

    public static boolean SAVE_TUNING_TO_HUB = false;
    public static boolean CLEAR_SAVED_TUNING = false;

    public static double readBatteryVoltage(HardwareMap hardwareMap) {
        double voltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double reading = sensor.getVoltage();
            if (reading > 0) {
                voltage = Math.min(voltage, reading);
            }
        }
        if (voltage == Double.POSITIVE_INFINITY) {
            return FLYWHEEL_VOLTAGE_HIGH;
        }
        return voltage;
    }

    public static double pollenPower(HardwareMap hardwareMap) {
        return flywheelPowerForVoltage(readBatteryVoltage(hardwareMap));
    }

    /**
     * Pollen flywheel curve. Above 13.0 V uses the high power, the 12.3-12.6 V
     * band blends mid to low, and anything under 12.3 V uses the low power.
     */
    public static double flywheelPowerForVoltage(double voltage) {
        double base;
        if (voltage >= FLYWHEEL_VOLTAGE_HIGH) {
            base = FLYWHEEL_POWER_HIGH;
        } else if (voltage >= FLYWHEEL_VOLTAGE_MID) {
            base = FLYWHEEL_POWER_MID;
        } else if (voltage <= FLYWHEEL_VOLTAGE_LOW) {
            base = FLYWHEEL_POWER_LOW;
        } else {
            double span = FLYWHEEL_VOLTAGE_MID - FLYWHEEL_VOLTAGE_LOW;
            double drop = (FLYWHEEL_VOLTAGE_MID - voltage) / span;
            base = FLYWHEEL_POWER_MID + drop * (FLYWHEEL_POWER_LOW - FLYWHEEL_POWER_MID);
        }
        return Math.max(0.0, Math.min(1.0, base + FLYWHEEL_POWER_MOD));
    }

    /**
     * @param measuredOverride a MEASURED_PARK_* field. Negative means no stopwatch value.
     * @param sketchSeconds    kinematic cost of parking from the estimated exit
     */
    public static double parkSeconds(double measuredOverride, double sketchSeconds) {
        return parkSecondsAreMeasured(measuredOverride, sketchSeconds) ? measuredOverride : sketchSeconds;
    }

    public static boolean parkSecondsAreMeasured(double measuredOverride, double sketchSeconds) {
        return measuredOverride > sketchSeconds;
    }

    public static boolean launcherTargetIsSet() {
        return LAUNCHER_TARGET_TICKS_PER_SEC > 0.0;
    }

    public static int preloadCount() {
        if (PRELOAD_COUNT < 0) {
            return 0;
        }
        if (PRELOAD_COUNT > 4) {
            return 4;
        }
        return PRELOAD_COUNT;
    }

    /**
     * Green once the encoder stops climbing and holds the speed this pollen power produces.
     * {@code cap} is the voltage curve for this moment. {@code commandedPower} is what was just requested.
     */
    public static final class LauncherSpeedTracker {
        private double peakTicksPerSec;
        private long peakMs;

        public boolean atShootSpeed(double commandedPower, double cap, double ticksPerSec) {
            boolean atCap = cap > 0.0
                    && Math.abs(commandedPower) >= cap * LAUNCHER_READY_FRACTION;
            if (!atCap) {
                peakTicksPerSec = 0.0;
                peakMs = 0L;
                return false;
            }
            long nowMs = System.currentTimeMillis();
            if (ticksPerSec > peakTicksPerSec * 1.02) {
                peakTicksPerSec = ticksPerSec;
                peakMs = nowMs;
            }
            return peakTicksPerSec >= LAUNCHER_MIN_TICKS_PER_SEC
                    && ticksPerSec >= peakTicksPerSec * LAUNCHER_SPEED_HOLD
                    && nowMs - peakMs >= LAUNCHER_SETTLE_MS;
        }
    }
}
