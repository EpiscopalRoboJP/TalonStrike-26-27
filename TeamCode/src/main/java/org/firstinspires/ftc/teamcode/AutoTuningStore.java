package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONObject;

import java.io.File;

/**
 * Persists live FTC Dashboard tuning values to the Control Hub so practice-zone
 * adjustments survive a Robot Controller restart or battery swap.
 */
public final class AutoTuningStore {
    public static final String FILE_NAME = "auto_tuning.json";

    private static boolean loadedOnBoot = false;
    private static String status = "CODE DEFAULTS";

    private AutoTuningStore() {
    }

    public static String statusLabel() {
        return status;
    }

    /**
     * Loads saved tuning values once per Robot Controller process startup.
     * Later OpMode inits keep whatever values are currently active in FTC Dashboard.
     */
    public static synchronized void loadOnce() {
        if (loadedOnBoot) {
            return;
        }
        loadedOnBoot = true;
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!file.exists()) {
                status = "CODE DEFAULTS";
                return;
            }
            JSONObject root = new JSONObject(ReadWriteFile.readFile(file));

            JSONObject profile = root.optJSONObject("autoProfile");
            if (profile != null) {
                AutoProfile.SHOOT_FORWARD_TILES = profile.optDouble("SHOOT_FORWARD_TILES", AutoProfile.SHOOT_FORWARD_TILES);
                AutoProfile.SHOOT_LEFT_TILES = profile.optDouble("SHOOT_LEFT_TILES", AutoProfile.SHOOT_LEFT_TILES);
                AutoProfile.SHOOT_HEADING_OFFSET_DEG = profile.optDouble("SHOOT_HEADING_OFFSET_DEG", AutoProfile.SHOOT_HEADING_OFFSET_DEG);
                AutoProfile.OFF_WALL_TILES = profile.optDouble("OFF_WALL_TILES", AutoProfile.OFF_WALL_TILES);
                AutoProfile.PARK_LANE_Y = profile.optDouble("PARK_LANE_Y", AutoProfile.PARK_LANE_Y);
                AutoProfile.PARK_SAFE_X = profile.optDouble("PARK_SAFE_X", AutoProfile.PARK_SAFE_X);
                AutoProfile.PARK_BACKOFF_TILES = profile.optDouble("PARK_BACKOFF_TILES", AutoProfile.PARK_BACKOFF_TILES);
                AutoProfile.LOADING_ZONE_CENTER_Y = profile.optDouble("LOADING_ZONE_CENTER_Y", AutoProfile.LOADING_ZONE_CENTER_Y);
                AutoProfile.WALL_CLEARANCE_IN = profile.optDouble("WALL_CLEARANCE_IN", AutoProfile.WALL_CLEARANCE_IN);
                AutoProfile.GARDEN_CENTER_X = profile.optDouble("GARDEN_CENTER_X", AutoProfile.GARDEN_CENTER_X);
                AutoProfile.GARDEN_PASS_CLEARANCE_IN = profile.optDouble("GARDEN_PASS_CLEARANCE_IN", AutoProfile.GARDEN_PASS_CLEARANCE_IN);
                AutoProfile.GARDEN_STATION_SPACING_IN = profile.optDouble("GARDEN_STATION_SPACING_IN", AutoProfile.GARDEN_STATION_SPACING_IN);
                AutoProfile.GARDEN_PUSH_IN = profile.optDouble("GARDEN_PUSH_IN", AutoProfile.GARDEN_PUSH_IN);
                AutoProfile.CYCLE_REAR_EXTENSION_IN = profile.optDouble("CYCLE_REAR_EXTENSION_IN", AutoProfile.CYCLE_REAR_EXTENSION_IN);
                AutoProfile.GARDEN_HEADING_OFFSET_DEG = profile.optDouble("GARDEN_HEADING_OFFSET_DEG", AutoProfile.GARDEN_HEADING_OFFSET_DEG);
                AutoProfile.CYCLE_START_X_OFFSET_IN = profile.optDouble("CYCLE_START_X_OFFSET_IN", AutoProfile.CYCLE_START_X_OFFSET_IN);
                AutoProfile.SECOND_SHOT_FORWARD_TILES = profile.optDouble("SECOND_SHOT_FORWARD_TILES", AutoProfile.SECOND_SHOT_FORWARD_TILES);
                AutoProfile.SECOND_SHOT_LEFT_TILES = profile.optDouble("SECOND_SHOT_LEFT_TILES", AutoProfile.SECOND_SHOT_LEFT_TILES);
                AutoProfile.SECOND_SHOT_HEADING_OFFSET_DEG = profile.optDouble("SECOND_SHOT_HEADING_OFFSET_DEG", AutoProfile.SECOND_SHOT_HEADING_OFFSET_DEG);
                AutoProfile.CYCLE_PREVIEW_FEED_SECONDS = profile.optDouble("CYCLE_PREVIEW_FEED_SECONDS", AutoProfile.CYCLE_PREVIEW_FEED_SECONDS);
                AutoProfile.SPINUP_SECONDS = profile.optDouble("SPINUP_SECONDS", AutoProfile.SPINUP_SECONDS);
                AutoProfile.GATE_FORWARD_BURSTS = profile.optInt("GATE_FORWARD_BURSTS", AutoProfile.GATE_FORWARD_BURSTS);
                AutoProfile.GATE_FORWARD_BURST_SECONDS = profile.optDouble("GATE_FORWARD_BURST_SECONDS", AutoProfile.GATE_FORWARD_BURST_SECONDS);
                AutoProfile.GATE_FORWARD_RECOVER_SECONDS = profile.optDouble("GATE_FORWARD_RECOVER_SECONDS", AutoProfile.GATE_FORWARD_RECOVER_SECONDS);
                AutoProfile.GATE_TICK_ON_SECONDS = profile.optDouble("GATE_TICK_ON_SECONDS", AutoProfile.GATE_TICK_ON_SECONDS);
                AutoProfile.GATE_TICK_OFF_SECONDS = profile.optDouble("GATE_TICK_OFF_SECONDS", AutoProfile.GATE_TICK_OFF_SECONDS);
                AutoProfile.GATE_TICK_COUNT = profile.optInt("GATE_TICK_COUNT", AutoProfile.GATE_TICK_COUNT);
                AutoProfile.GATE_TAIL_SECONDS = profile.optDouble("GATE_TAIL_SECONDS", AutoProfile.GATE_TAIL_SECONDS);
                AutoProfile.BUMP_HOLD_SECONDS = profile.optDouble("BUMP_HOLD_SECONDS", AutoProfile.BUMP_HOLD_SECONDS);
                AutoProfile.PARTY_UNTIL_SECONDS = profile.optDouble("PARTY_UNTIL_SECONDS", AutoProfile.PARTY_UNTIL_SECONDS);
            }

            JSONObject auto = root.optJSONObject("biobuzzAuto");
            if (auto != null) {
                BiobuzzMechanisms.FLYWHEEL_POWER_MOD = auto.optDouble("FLYWHEEL_POWER_MOD", BiobuzzMechanisms.FLYWHEEL_POWER_MOD);
                BiobuzzMechanisms.FLYWHEEL_POWER_HIGH = auto.optDouble("FLYWHEEL_POWER_HIGH", BiobuzzMechanisms.FLYWHEEL_POWER_HIGH);
                BiobuzzMechanisms.FLYWHEEL_POWER_MID = auto.optDouble("FLYWHEEL_POWER_MID", BiobuzzMechanisms.FLYWHEEL_POWER_MID);
                BiobuzzMechanisms.FLYWHEEL_POWER_LOW = auto.optDouble("FLYWHEEL_POWER_LOW", BiobuzzMechanisms.FLYWHEEL_POWER_LOW);
                BiobuzzMechanisms.INTAKE_FEED_POWER = auto.optDouble("INTAKE_FEED_POWER", BiobuzzMechanisms.INTAKE_FEED_POWER);
                BiobuzzMechanisms.SHOOT_CUTOFF_SECONDS = auto.optDouble("SHOOT_CUTOFF_SECONDS", BiobuzzMechanisms.SHOOT_CUTOFF_SECONDS);
                BiobuzzMechanisms.SWEEP_CUTOFF_SECONDS = auto.optDouble("SWEEP_CUTOFF_SECONDS", BiobuzzMechanisms.SWEEP_CUTOFF_SECONDS);
                BiobuzzMechanisms.BUMP_BACK_POWER = auto.optDouble("BUMP_BACK_POWER", BiobuzzMechanisms.BUMP_BACK_POWER);
                BiobuzzMechanisms.JOSTLE_POWER = auto.optDouble("JOSTLE_POWER", BiobuzzMechanisms.JOSTLE_POWER);
                BiobuzzMechanisms.GATE_REVERSE_SECONDS = auto.optDouble("GATE_REVERSE_SECONDS", BiobuzzMechanisms.GATE_REVERSE_SECONDS);
                BiobuzzMechanisms.AUTO_PLAN_DEADLINE_SECONDS = auto.optDouble("AUTO_PLAN_DEADLINE_SECONDS", BiobuzzMechanisms.AUTO_PLAN_DEADLINE_SECONDS);
                BiobuzzMechanisms.TIME_BUFFER_SECONDS = auto.optDouble("TIME_BUFFER_SECONDS", BiobuzzMechanisms.TIME_BUFFER_SECONDS);
                BiobuzzMechanisms.MEASURED_PARK_FROM_SHOT_SECONDS = auto.optDouble("MEASURED_PARK_FROM_SHOT_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_SHOT_SECONDS);
                BiobuzzMechanisms.MEASURED_PARK_FROM_GARDEN_SECONDS = auto.optDouble("MEASURED_PARK_FROM_GARDEN_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_GARDEN_SECONDS);
                BiobuzzMechanisms.MEASURED_PARK_FROM_RETURN_SECONDS = auto.optDouble("MEASURED_PARK_FROM_RETURN_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_RETURN_SECONDS);
                BiobuzzMechanisms.MEASURED_PARK_FROM_AIM_SECONDS = auto.optDouble("MEASURED_PARK_FROM_AIM_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_AIM_SECONDS);
                BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC = auto.optDouble("LAUNCHER_TARGET_TICKS_PER_SEC", BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC);
                BiobuzzMechanisms.LAUNCHER_TARGET_BAND = auto.optDouble("LAUNCHER_TARGET_BAND", BiobuzzMechanisms.LAUNCHER_TARGET_BAND);
                BiobuzzMechanisms.FEED_RECOVERY_SECONDS = auto.optDouble("FEED_RECOVERY_SECONDS", BiobuzzMechanisms.FEED_RECOVERY_SECONDS);
                BiobuzzMechanisms.FEED_JAM_WINDOW_SECONDS = auto.optDouble("FEED_JAM_WINDOW_SECONDS", BiobuzzMechanisms.FEED_JAM_WINDOW_SECONDS);
                BiobuzzMechanisms.FEED_PULSE_SECONDS = auto.optDouble("FEED_PULSE_SECONDS", BiobuzzMechanisms.FEED_PULSE_SECONDS);
                BiobuzzMechanisms.FOUR_BALL_FEED_BUDGET_SECONDS = auto.optDouble("FOUR_BALL_FEED_BUDGET_SECONDS", BiobuzzMechanisms.FOUR_BALL_FEED_BUDGET_SECONDS);
                BiobuzzMechanisms.THROAT_BALL_MAX_INCHES = auto.optDouble("THROAT_BALL_MAX_INCHES", BiobuzzMechanisms.THROAT_BALL_MAX_INCHES);
                BiobuzzMechanisms.THROAT_DEBOUNCE_READS = auto.optInt("THROAT_DEBOUNCE_READS", BiobuzzMechanisms.THROAT_DEBOUNCE_READS);
                BiobuzzMechanisms.TIP_PAUSE_SECONDS = auto.optDouble("TIP_PAUSE_SECONDS", BiobuzzMechanisms.TIP_PAUSE_SECONDS);
                BiobuzzMechanisms.PRELOAD_COUNT = auto.optInt("PRELOAD_COUNT", BiobuzzMechanisms.PRELOAD_COUNT);
                BiobuzzMechanisms.BLUE_SIDE = auto.optBoolean("BLUE_SIDE", BiobuzzMechanisms.BLUE_SIDE);
                BiobuzzMechanisms.MEASURED_GARDEN_SECONDS = auto.optDouble("MEASURED_GARDEN_SECONDS", BiobuzzMechanisms.MEASURED_GARDEN_SECONDS);
                BiobuzzMechanisms.MEASURED_RETURN_SECONDS = auto.optDouble("MEASURED_RETURN_SECONDS", BiobuzzMechanisms.MEASURED_RETURN_SECONDS);
                BiobuzzMechanisms.MEASURED_FEED_SECONDS = auto.optDouble("MEASURED_FEED_SECONDS", BiobuzzMechanisms.MEASURED_FEED_SECONDS);
                BiobuzzMechanisms.AIM_BEARING_SIGN = auto.optDouble("AIM_BEARING_SIGN", BiobuzzMechanisms.AIM_BEARING_SIGN);
                BiobuzzMechanisms.MAX_AIM_CORRECTION_DEG = auto.optDouble("MAX_AIM_CORRECTION_DEG", BiobuzzMechanisms.MAX_AIM_CORRECTION_DEG);
                BiobuzzMechanisms.TIP_ROLL_DEGREES = auto.optDouble("TIP_ROLL_DEGREES", BiobuzzMechanisms.TIP_ROLL_DEGREES);
                BiobuzzMechanisms.MIN_CLUSTER_PERCENT = auto.optInt("MIN_CLUSTER_PERCENT", BiobuzzMechanisms.MIN_CLUSTER_PERCENT);
                BiobuzzMechanisms.GARDEN_STUCK_SECONDS = auto.optDouble("GARDEN_STUCK_SECONDS", BiobuzzMechanisms.GARDEN_STUCK_SECONDS);
            }

            JSONObject drive = root.optJSONObject("mecanumDrive");
            if (drive != null) {
                MecanumDrive.Params p = MecanumDrive.PARAMS;
                p.inPerTick = drive.optDouble("inPerTick", p.inPerTick);
                p.lateralInPerTick = drive.optDouble("lateralInPerTick", p.lateralInPerTick);
                p.trackWidthTicks = drive.optDouble("trackWidthTicks", p.trackWidthTicks);
                p.kS = drive.optDouble("kS", p.kS);
                p.kV = drive.optDouble("kV", p.kV);
                p.kA = drive.optDouble("kA", p.kA);
                p.maxWheelVel = drive.optDouble("maxWheelVel", p.maxWheelVel);
                p.minProfileAccel = drive.optDouble("minProfileAccel", p.minProfileAccel);
                p.maxProfileAccel = drive.optDouble("maxProfileAccel", p.maxProfileAccel);
                p.maxAngVel = drive.optDouble("maxAngVel", p.maxAngVel);
                p.maxAngAccel = drive.optDouble("maxAngAccel", p.maxAngAccel);
                p.axialGain = drive.optDouble("axialGain", p.axialGain);
                p.lateralGain = drive.optDouble("lateralGain", p.lateralGain);
                p.headingGain = drive.optDouble("headingGain", p.headingGain);
                p.axialVelGain = drive.optDouble("axialVelGain", p.axialVelGain);
                p.lateralVelGain = drive.optDouble("lateralVelGain", p.lateralVelGain);
                p.headingVelGain = drive.optDouble("headingVelGain", p.headingVelGain);
                p.settleTranslationIn = drive.optDouble("settleTranslationIn", p.settleTranslationIn);
                p.settleHeadingDeg = drive.optDouble("settleHeadingDeg", p.settleHeadingDeg);
                p.settleTimeoutSeconds = drive.optDouble("settleTimeoutSeconds", p.settleTimeoutSeconds);
            }

            JSONObject odom = root.optJSONObject("threeDeadWheel");
            if (odom != null) {
                ThreeDeadWheelLocalizer.Params o = ThreeDeadWheelLocalizer.PARAMS;
                o.par0YTicks = odom.optDouble("par0YTicks", o.par0YTicks);
                o.par1YTicks = odom.optDouble("par1YTicks", o.par1YTicks);
                o.perpXTicks = odom.optDouble("perpXTicks", o.perpXTicks);
                o.par0Reversed = odom.optBoolean("par0Reversed", o.par0Reversed);
                o.par1Reversed = odom.optBoolean("par1Reversed", o.par1Reversed);
                o.perpReversed = odom.optBoolean("perpReversed", o.perpReversed);
            }

            status = "SAVED FILE (" + FILE_NAME + ")";
        } catch (Exception e) {
            status = "LOAD ERR: " + e.getMessage();
        }
    }

    public static synchronized void saveCurrent() {
        try {
            JSONObject profile = new JSONObject();
            profile.put("SHOOT_FORWARD_TILES", AutoProfile.SHOOT_FORWARD_TILES);
            profile.put("SHOOT_LEFT_TILES", AutoProfile.SHOOT_LEFT_TILES);
            profile.put("SHOOT_HEADING_OFFSET_DEG", AutoProfile.SHOOT_HEADING_OFFSET_DEG);
            profile.put("OFF_WALL_TILES", AutoProfile.OFF_WALL_TILES);
            profile.put("PARK_LANE_Y", AutoProfile.PARK_LANE_Y);
            profile.put("PARK_SAFE_X", AutoProfile.PARK_SAFE_X);
            profile.put("PARK_BACKOFF_TILES", AutoProfile.PARK_BACKOFF_TILES);
            profile.put("LOADING_ZONE_CENTER_Y", AutoProfile.LOADING_ZONE_CENTER_Y);
            profile.put("WALL_CLEARANCE_IN", AutoProfile.WALL_CLEARANCE_IN);
            profile.put("GARDEN_CENTER_X", AutoProfile.GARDEN_CENTER_X);
            profile.put("GARDEN_PASS_CLEARANCE_IN", AutoProfile.GARDEN_PASS_CLEARANCE_IN);
            profile.put("GARDEN_STATION_SPACING_IN", AutoProfile.GARDEN_STATION_SPACING_IN);
            profile.put("GARDEN_PUSH_IN", AutoProfile.GARDEN_PUSH_IN);
            profile.put("CYCLE_REAR_EXTENSION_IN", AutoProfile.CYCLE_REAR_EXTENSION_IN);
            profile.put("GARDEN_HEADING_OFFSET_DEG", AutoProfile.GARDEN_HEADING_OFFSET_DEG);
            profile.put("CYCLE_START_X_OFFSET_IN", AutoProfile.CYCLE_START_X_OFFSET_IN);
            profile.put("SECOND_SHOT_FORWARD_TILES", AutoProfile.SECOND_SHOT_FORWARD_TILES);
            profile.put("SECOND_SHOT_LEFT_TILES", AutoProfile.SECOND_SHOT_LEFT_TILES);
            profile.put("SECOND_SHOT_HEADING_OFFSET_DEG", AutoProfile.SECOND_SHOT_HEADING_OFFSET_DEG);
            profile.put("CYCLE_PREVIEW_FEED_SECONDS", AutoProfile.CYCLE_PREVIEW_FEED_SECONDS);
            profile.put("SPINUP_SECONDS", AutoProfile.SPINUP_SECONDS);
            profile.put("GATE_FORWARD_BURSTS", AutoProfile.GATE_FORWARD_BURSTS);
            profile.put("GATE_FORWARD_BURST_SECONDS", AutoProfile.GATE_FORWARD_BURST_SECONDS);
            profile.put("GATE_FORWARD_RECOVER_SECONDS", AutoProfile.GATE_FORWARD_RECOVER_SECONDS);
            profile.put("GATE_TICK_ON_SECONDS", AutoProfile.GATE_TICK_ON_SECONDS);
            profile.put("GATE_TICK_OFF_SECONDS", AutoProfile.GATE_TICK_OFF_SECONDS);
            profile.put("GATE_TICK_COUNT", AutoProfile.GATE_TICK_COUNT);
            profile.put("GATE_TAIL_SECONDS", AutoProfile.GATE_TAIL_SECONDS);
            profile.put("BUMP_HOLD_SECONDS", AutoProfile.BUMP_HOLD_SECONDS);
            profile.put("PARTY_UNTIL_SECONDS", AutoProfile.PARTY_UNTIL_SECONDS);

            JSONObject auto = new JSONObject();
            auto.put("FLYWHEEL_POWER_MOD", BiobuzzMechanisms.FLYWHEEL_POWER_MOD);
            auto.put("FLYWHEEL_POWER_HIGH", BiobuzzMechanisms.FLYWHEEL_POWER_HIGH);
            auto.put("FLYWHEEL_POWER_MID", BiobuzzMechanisms.FLYWHEEL_POWER_MID);
            auto.put("FLYWHEEL_POWER_LOW", BiobuzzMechanisms.FLYWHEEL_POWER_LOW);
            auto.put("INTAKE_FEED_POWER", BiobuzzMechanisms.INTAKE_FEED_POWER);
            auto.put("SHOOT_CUTOFF_SECONDS", BiobuzzMechanisms.SHOOT_CUTOFF_SECONDS);
            auto.put("SWEEP_CUTOFF_SECONDS", BiobuzzMechanisms.SWEEP_CUTOFF_SECONDS);
            auto.put("BUMP_BACK_POWER", BiobuzzMechanisms.BUMP_BACK_POWER);
            auto.put("JOSTLE_POWER", BiobuzzMechanisms.JOSTLE_POWER);
            auto.put("GATE_REVERSE_SECONDS", BiobuzzMechanisms.GATE_REVERSE_SECONDS);
            auto.put("AUTO_PLAN_DEADLINE_SECONDS", BiobuzzMechanisms.AUTO_PLAN_DEADLINE_SECONDS);
            auto.put("TIME_BUFFER_SECONDS", BiobuzzMechanisms.TIME_BUFFER_SECONDS);
            auto.put("MEASURED_PARK_FROM_SHOT_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_SHOT_SECONDS);
            auto.put("MEASURED_PARK_FROM_GARDEN_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_GARDEN_SECONDS);
            auto.put("MEASURED_PARK_FROM_RETURN_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_RETURN_SECONDS);
            auto.put("MEASURED_PARK_FROM_AIM_SECONDS", BiobuzzMechanisms.MEASURED_PARK_FROM_AIM_SECONDS);
            auto.put("LAUNCHER_TARGET_TICKS_PER_SEC", BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC);
            auto.put("LAUNCHER_TARGET_BAND", BiobuzzMechanisms.LAUNCHER_TARGET_BAND);
            auto.put("FEED_RECOVERY_SECONDS", BiobuzzMechanisms.FEED_RECOVERY_SECONDS);
            auto.put("FEED_JAM_WINDOW_SECONDS", BiobuzzMechanisms.FEED_JAM_WINDOW_SECONDS);
            auto.put("FEED_PULSE_SECONDS", BiobuzzMechanisms.FEED_PULSE_SECONDS);
            auto.put("FOUR_BALL_FEED_BUDGET_SECONDS", BiobuzzMechanisms.FOUR_BALL_FEED_BUDGET_SECONDS);
            auto.put("THROAT_BALL_MAX_INCHES", BiobuzzMechanisms.THROAT_BALL_MAX_INCHES);
            auto.put("THROAT_DEBOUNCE_READS", BiobuzzMechanisms.THROAT_DEBOUNCE_READS);
            auto.put("TIP_PAUSE_SECONDS", BiobuzzMechanisms.TIP_PAUSE_SECONDS);
            auto.put("PRELOAD_COUNT", BiobuzzMechanisms.PRELOAD_COUNT);
            auto.put("BLUE_SIDE", BiobuzzMechanisms.BLUE_SIDE);
            auto.put("MEASURED_GARDEN_SECONDS", BiobuzzMechanisms.MEASURED_GARDEN_SECONDS);
            auto.put("MEASURED_RETURN_SECONDS", BiobuzzMechanisms.MEASURED_RETURN_SECONDS);
            auto.put("MEASURED_FEED_SECONDS", BiobuzzMechanisms.MEASURED_FEED_SECONDS);
            auto.put("AIM_BEARING_SIGN", BiobuzzMechanisms.AIM_BEARING_SIGN);
            auto.put("MAX_AIM_CORRECTION_DEG", BiobuzzMechanisms.MAX_AIM_CORRECTION_DEG);
            auto.put("TIP_ROLL_DEGREES", BiobuzzMechanisms.TIP_ROLL_DEGREES);
            auto.put("MIN_CLUSTER_PERCENT", BiobuzzMechanisms.MIN_CLUSTER_PERCENT);
            auto.put("GARDEN_STUCK_SECONDS", BiobuzzMechanisms.GARDEN_STUCK_SECONDS);

            MecanumDrive.Params p = MecanumDrive.PARAMS;
            JSONObject drive = new JSONObject();
            drive.put("inPerTick", p.inPerTick);
            drive.put("lateralInPerTick", p.lateralInPerTick);
            drive.put("trackWidthTicks", p.trackWidthTicks);
            drive.put("kS", p.kS);
            drive.put("kV", p.kV);
            drive.put("kA", p.kA);
            drive.put("maxWheelVel", p.maxWheelVel);
            drive.put("minProfileAccel", p.minProfileAccel);
            drive.put("maxProfileAccel", p.maxProfileAccel);
            drive.put("maxAngVel", p.maxAngVel);
            drive.put("maxAngAccel", p.maxAngAccel);
            drive.put("axialGain", p.axialGain);
            drive.put("lateralGain", p.lateralGain);
            drive.put("headingGain", p.headingGain);
            drive.put("axialVelGain", p.axialVelGain);
            drive.put("lateralVelGain", p.lateralVelGain);
            drive.put("headingVelGain", p.headingVelGain);
            drive.put("settleTranslationIn", p.settleTranslationIn);
            drive.put("settleHeadingDeg", p.settleHeadingDeg);
            drive.put("settleTimeoutSeconds", p.settleTimeoutSeconds);

            ThreeDeadWheelLocalizer.Params o = ThreeDeadWheelLocalizer.PARAMS;
            JSONObject odom = new JSONObject();
            odom.put("par0YTicks", o.par0YTicks);
            odom.put("par1YTicks", o.par1YTicks);
            odom.put("perpXTicks", o.perpXTicks);
            odom.put("par0Reversed", o.par0Reversed);
            odom.put("par1Reversed", o.par1Reversed);
            odom.put("perpReversed", o.perpReversed);

            JSONObject root = new JSONObject();
            root.put("autoProfile", profile);
            root.put("biobuzzAuto", auto);
            root.put("mecanumDrive", drive);
            root.put("threeDeadWheel", odom);

            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            ReadWriteFile.writeFile(file, root.toString(2));
            status = "SAVED TO HUB OK";
        } catch (Exception e) {
            status = "SAVE ERR: " + e.getMessage();
        }
    }

    public static synchronized void clearSaved() {
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!file.exists() || file.delete()) {
                status = "CLEARED (restart RC for defaults)";
            } else {
                status = "CLEAR FAILED";
            }
        } catch (Exception e) {
            status = "CLEAR ERR: " + e.getMessage();
        }
    }
}
