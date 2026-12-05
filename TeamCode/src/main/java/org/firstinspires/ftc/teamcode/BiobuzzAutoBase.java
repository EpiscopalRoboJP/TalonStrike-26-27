package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.acmerobotics.roadrunner.Actions.now;

/**
 * Shared autonomous runner. Subclasses only choose the route.
 * Shooting runs the launcher and intake together while the gate ticks on and off.
 * The A1 sweep backs the intake into the audience wall, then pulls clear.
 */
public abstract class BiobuzzAutoBase extends LinearOpMode {
    private static final int PHASE_SPINUP = 0;
    private static final int PHASE_TICK = 1;

    // Full deploy stroke from BiobuzzTeleop. Longer than this stalls the servo at the stop.
    private static final double JAVELIN_RUN_SECONDS = 13.0;

    protected DcMotorEx laucher;
    protected CRServo intake;
    protected CRServo gate;
    protected CRServo javelin;
    protected MecanumDrive drive;
    protected RgbIndicator indicator;

    protected String stage = "init";
    protected String stageNote = "";
    protected final ElapsedTime autoTimer = new ElapsedTime();
    private double launcherTicksPerSec;
    private boolean launcherAtSpeed;
    private final BiobuzzMechanisms.LauncherSpeedTracker launcherSpeed =
            new BiobuzzMechanisms.LauncherSpeedTracker();

    @Override
    public void runOpMode() {
        AutoTuningStore.loadOnce();
        initHardware();

        while (opModeInInit()) {
            handleTuningPersistenceToggles();
            drive.updatePoseEstimate();
            updateIndicator();
            updateTelemetry();
        }

        if (!opModeIsActive()) {
            stopActuators();
            return;
        }

        autoTimer.reset();
        drive.localizer.setPose(startPose());
        runAuto();
        celebrate();
        stopActuators();
    }

    /** Where the robot is placed on the field. Delay starts on the far wall. */
    protected Pose2d startPose() {
        return AutoProfile.START;
    }

    protected abstract void runAuto();

    /**
     * After the route, sit in party colors until PARTY_UNTIL_SECONDS so the
     * lights keep showing off without moving the robot.
     */
    private void celebrate() {
        if (indicator == null) {
            return;
        }
        stage = "party";
        while (opModeIsActive() && autoTimer.seconds() < AutoProfile.PARTY_UNTIL_SECONDS) {
            laucher.setPower(0);
            intake.setPower(0);
            gate.setPower(0);
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
            drive.updatePoseEstimate();
            indicator.update(
                    false,
                    false,
                    false,
                    false,
                    false,
                    false,
                    false,
                    true);
            updateTelemetry();
        }
    }

    private void initHardware() {
        intake = hardwareMap.get(CRServo.class, "Intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        laucher = hardwareMap.get(DcMotorEx.class, "Laucher");
        gate = hardwareMap.get(CRServo.class, "Gate");
        javelin = hardwareMap.get(CRServo.class, "Javelin");
        drive = new MecanumDrive(hardwareMap, startPose());

        laucher.setDirection(DcMotor.Direction.FORWARD);
        laucher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Power stays open-loop. The encoder is read for speed only.
        laucher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        indicator = RgbIndicator.attach(hardwareMap);
        stopActuators();
        onHardwareReady();
    }

    /** Optional cameras and sensors. Simple leaves this empty. */
    protected void onHardwareReady() {
    }

    /** Called from stopActuators so optional hardware can close. */
    protected void onStopActuators() {
    }

    /**
     * @param launcherOn pollen flywheel while this move runs
     * @param intakeOn intake while this move runs; the gate stays stopped
     */
    protected Action driveTo(
            Pose2d target,
            String stageName,
            boolean endsPark,
            boolean launcherOn,
            boolean intakeOn) {
        return driveTo(target, stageName, endsPark, launcherOn, intakeOn, false);
    }

    /**
     * @param settleEndpoint hold the end of each follow on this leg until the
     *                       pose is inside the settle window or the timeout fires.
     *                       Simple, Full, and Delay pass false.
     */
    protected Action driveTo(
            Pose2d target,
            String stageName,
            boolean endsPark,
            boolean launcherOn,
            boolean intakeOn,
            boolean settleEndpoint) {
        return new Action() {
            private Action inner;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                stage = stageName;
                drive.settleEndpoints = settleEndpoint;
                laucher.setPower(launcherOn ? pollenPower() : 0.0);
                intake.setPower(intakeOn ? BiobuzzMechanisms.INTAKE_FEED_POWER : 0.0);
                gate.setPower(0.0);
                if (inner == null) {
                    Pose2d pose = drive.localizer.getPose();
                    if (isNoOp(pose, target)) {
                        // Zero-length leg: skip so Road Runner is never asked to
                        // profile a path it cannot build.
                        drive.settleEndpoints = false;
                        idleShotMechanisms();
                        updateIndicator();
                        updateTelemetry();
                        return false;
                    }
                    inner = AutoProfile.append(
                            drive.actionBuilder(pose),
                            pose,
                            target.position,
                            target.heading.toDouble()).build();
                }
                boolean running = inner.run(packet);
                if (!running) {
                    drive.settleEndpoints = false;
                    if (endsPark) {
                        stage = "parked";
                    }
                }
                updateIndicator();
                updateTelemetry();
                return running;
            }
        };
    }

    /**
     * One A1 station: line up off the wall, back the intake into it, press, pull clear.
     * Skipped once the sweep cutoff has passed so the return shot and park still fit.
     */
    protected Action sweepIfTime(final double stationX) {
        return new Action() {
            private Action inner;
            private boolean decided;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (!decided) {
                    decided = true;
                    if (autoTimer.seconds() >= BiobuzzMechanisms.SWEEP_CUTOFF_SECONDS) {
                        return false;
                    }
                    inner = wallBumpIntake(stationX);
                }
                return inner.run(packet);
            }
        };
    }

    private Action wallBumpIntake(double stationX) {
        Pose2d standoff = AutoProfile.sweepStandoffPose(stationX);
        Pose2d wall = AutoProfile.sweepWallPose(stationX);
        return new SequentialAction(
                driveTo(standoff, "intake", false, false, true),
                driveTo(wall, "intake", false, false, true),
                bumpPress(),
                driveTo(standoff, "intake", false, false, true));
    }

    /**
     * Timed backup into the wall. Road Runner's profile would finish against the
     * wall and stall the wheels, so this press is open-loop and the dead wheels
     * keep integrating.
     */
    private Action bumpPress() {
        return new Action() {
            private double startedAt = -1;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                stage = "intake";
                laucher.setPower(0.0);
                gate.setPower(0.0);
                intake.setPower(BiobuzzMechanisms.INTAKE_FEED_POWER);
                drive.updatePoseEstimate();
                if (startedAt < 0) {
                    startedAt = now();
                }
                if (now() - startedAt >= AutoProfile.BUMP_HOLD_SECONDS) {
                    drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
                    updateIndicator();
                    updateTelemetry();
                    return false;
                }
                drive.setDrivePowers(new PoseVelocity2d(
                        new Vector2d(-BiobuzzMechanisms.BUMP_BACK_POWER, 0), 0));
                updateIndicator();
                updateTelemetry();
                return true;
            }
        };
    }

    /**
     * Sit perfectly still in party colors for {@code seconds}. Used by the delay
     * route before its volley; the robot is not commanded to move at all.
     */
    protected Action holdWithRainbow(final double seconds) {
        return new Action() {
            private double startedAt = -1;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                stage = "wait";
                if (startedAt < 0) {
                    startedAt = now();
                }
                laucher.setPower(0.0);
                intake.setPower(0.0);
                gate.setPower(0.0);
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
                drive.updatePoseEstimate();
                indicator.update(
                        false,
                        false,
                        false,
                        false,
                        false,
                        false,
                        false,
                        true);
                updateTelemetry();
                return now() - startedAt < seconds && opModeIsActive();
            }
        };
    }

    protected Action shoot(final String stageName) {
        return shoot(stageName, BiobuzzMechanisms.SHOOT_CUTOFF_SECONDS);
    }

    /**
     * Simple, Full, and Delay volley. Alternating gate ticks, with a reverse on
     * the odd ticks. The cycle uses {@link FastFeeder} instead.
     *
     * Spin up (or until the encoder holds speed) with the intake already running,
     * then tick the gate on for half a second and off for half a second.
     * Launcher and intake stay on for every tick. Each tick alternates the gate
     * direction so a jammed ball is pulled back before the next feed.
     * Cut off at {@code cutoffSeconds} so the park still runs.
     */
    protected Action shoot(final String stageName, final double cutoffSeconds) {
        return new Action() {
            private double phaseStart = -1;
            private int phase = PHASE_SPINUP;
            private int tickIndex;
            private boolean gateOpen;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                stage = stageName;
                double cap = pollenPower();
                laucher.setPower(cap);
                drive.updatePoseEstimate();
                double ticks = readLauncherTicksPerSec();
                launcherAtSpeed = launcherSpeed.atShootSpeed(laucher.getPower(), cap, ticks);
                if (autoTimer.seconds() >= cutoffSeconds) {
                    idleShotMechanisms();
                    updateIndicator();
                    updateTelemetry();
                    return false;
                }
                if (phaseStart < 0) {
                    phaseStart = now();
                }
                if (!advanceShotPhases()) {
                    idleShotMechanisms();
                    updateIndicator();
                    updateTelemetry();
                    return false;
                }

                boolean feeding = phase == PHASE_TICK && gateOpen;
                intake.setPower(BiobuzzMechanisms.INTAKE_FEED_POWER);
                gate.setPower(gatePowerFor(tickIndex, feeding, now() - phaseStart));
                drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
                updateIndicator();
                updateTelemetry();
                return true;
            }

            /**
             * Even ticks feed forward for the full pulse. Odd ticks reverse only
             * for GATE_REVERSE_SECONDS, just enough to knock a jam loose, then
             * sit stopped for the rest of the tick.
             */
            private double gatePowerFor(int tick, boolean feeding, double openElapsed) {
                if (!feeding) {
                    return 0.0;
                }
                if (tick % 2 == 0) {
                    return BiobuzzMechanisms.GATE_POWER;
                }
                return openElapsed < BiobuzzMechanisms.GATE_REVERSE_SECONDS
                        ? -BiobuzzMechanisms.GATE_POWER
                        : 0.0;
            }

            private boolean advanceShotPhases() {
                int steps = 0;
                int stepLimit = Math.max(1, AutoProfile.GATE_TICK_COUNT) * 2 + 4;
                while (steps < stepLimit) {
                    steps++;
                    double phaseElapsed = now() - phaseStart;
                    if (phase == PHASE_SPINUP) {
                        boolean spun = launcherAtSpeed || phaseElapsed >= AutoProfile.SPINUP_SECONDS;
                        if (!spun) {
                            return true;
                        }
                        if (AutoProfile.GATE_TICK_COUNT <= 0) {
                            return false;
                        }
                        phase = PHASE_TICK;
                        tickIndex = 0;
                        gateOpen = true;
                        phaseStart = now();
                        continue;
                    }
                    double limit = gateOpen
                            ? AutoProfile.GATE_TICK_ON_SECONDS
                            : AutoProfile.GATE_TICK_OFF_SECONDS;
                    if (phaseElapsed < limit) {
                        return true;
                    }
                    if (gateOpen) {
                        gateOpen = false;
                        phaseStart = now();
                        continue;
                    }
                    tickIndex++;
                    if (tickIndex >= AutoProfile.GATE_TICK_COUNT) {
                        return false;
                    }
                    gateOpen = true;
                    phaseStart = now();
                }
                return true;
            }
        };
    }

    protected Action deployJavelin() {
        return new Action() {
            private double startedAt = -1;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                if (startedAt < 0) {
                    startedAt = now();
                    javelin.setPower(-BiobuzzMechanisms.JAVELIN_POWER);
                }
                if (now() - startedAt >= JAVELIN_RUN_SECONDS) {
                    javelin.setPower(0);
                    return false;
                }
                return true;
            }
        };
    }

    protected void setMechanisms(double launcherPower, double intakePower, double gatePower) {
        laucher.setPower(launcherPower);
        intake.setPower(intakePower);
        gate.setPower(gatePower);
    }

    protected void commandShot(double launcherPower, double intakePower, double gatePower) {
        setMechanisms(launcherPower, intakePower, gatePower);
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        drive.updatePoseEstimate();
    }

    protected void refreshFeedback() {
        updateIndicator();
        updateTelemetry();
    }

    protected double currentPollenPower() {
        return pollenPower();
    }

    protected double currentLauncherTicks() {
        return readLauncherTicksPerSec();
    }

    /**
     * Ready to feed. A target above 0 must sit inside the band.
     * A target of 0 uses the existing peak-hold tracker and is not a measured shot speed.
     */
    protected boolean flywheelReady() {
        double cap = pollenPower();
        double ticks = readLauncherTicksPerSec();
        if (BiobuzzMechanisms.launcherTargetIsSet()) {
            double target = BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC;
            double band = Math.max(0.0, BiobuzzMechanisms.LAUNCHER_TARGET_BAND);
            return ticks >= target * (1.0 - band) && ticks <= target * (1.0 + band);
        }
        return launcherSpeed.atShootSpeed(laucher.getPower(), cap, ticks);
    }

    private void idleShotMechanisms() {
        intake.setPower(0);
        gate.setPower(0);
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }

    private void stopActuators() {
        onStopActuators();
        if (drive != null) {
            drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        }
        if (intake != null) {
            intake.setPower(0);
        }
        if (laucher != null) {
            laucher.setPower(0);
        }
        if (gate != null) {
            gate.setPower(0);
        }
        if (javelin != null) {
            javelin.setPower(0);
        }
        if (indicator != null) {
            indicator.off();
        }
    }

    private void handleTuningPersistenceToggles() {
        if (BiobuzzMechanisms.SAVE_TUNING_TO_HUB) {
            BiobuzzMechanisms.SAVE_TUNING_TO_HUB = false;
            AutoTuningStore.saveCurrent();
        }
        if (BiobuzzMechanisms.CLEAR_SAVED_TUNING) {
            BiobuzzMechanisms.CLEAR_SAVED_TUNING = false;
            AutoTuningStore.clearSaved();
        }
    }

    private double pollenPower() {
        return BiobuzzMechanisms.pollenPower(hardwareMap);
    }

    private void updateIndicator() {
        if (indicator == null || laucher == null) {
            return;
        }
        double ticksPerSec = readLauncherTicksPerSec();
        launcherAtSpeed = launcherSpeed.atShootSpeed(laucher.getPower(), pollenPower(), ticksPerSec);
        indicator.update(
                robotMoving(),
                Math.abs(intake.getPower()) > BiobuzzMechanisms.MOVE_COMMAND,
                ticksPerSec >= BiobuzzMechanisms.LAUNCHER_MOVE_TICKS_PER_SEC,
                false,
                false,
                false,
                launcherAtSpeed,
                false);
    }

    /**
     * True when the leg would ask Road Runner for a path it cannot build: no
     * translation and no turn past the same thresholds AutoProfile.append uses.
     */
    private static boolean isNoOp(Pose2d from, Pose2d to) {
        double dx = to.position.x - from.position.x;
        double dy = to.position.y - from.position.y;
        double dTheta = to.heading.toDouble() - from.heading.toDouble();
        while (dTheta > Math.PI) {
            dTheta -= 2.0 * Math.PI;
        }
        while (dTheta < -Math.PI) {
            dTheta += 2.0 * Math.PI;
        }
        return Math.hypot(dx, dy) < AutoProfile.MIN_MOVE_IN
                && Math.abs(dTheta) < AutoProfile.MIN_TURN_RAD;
    }

    private boolean robotMoving() {
        return Math.abs(drive.leftFront.getPower()) > BiobuzzMechanisms.MOVE_COMMAND
                || Math.abs(drive.leftBack.getPower()) > BiobuzzMechanisms.MOVE_COMMAND
                || Math.abs(drive.rightFront.getPower()) > BiobuzzMechanisms.MOVE_COMMAND
                || Math.abs(drive.rightBack.getPower()) > BiobuzzMechanisms.MOVE_COMMAND;
    }

    private double readLauncherTicksPerSec() {
        if (laucher == null) {
            launcherTicksPerSec = 0.0;
            return 0.0;
        }
        launcherTicksPerSec = Math.abs(laucher.getVelocity());
        return launcherTicksPerSec;
    }

    private void updateTelemetry() {
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Stage", stage);
        telemetry.addData("Note", stageNote);
        telemetry.addData("Tuning", AutoTuningStore.statusLabel());
        telemetry.addData("Settle", "%s  %.2f s", drive.lastSettleResult, drive.lastSettleSeconds);
        telemetry.addData("Clearance park", AutoProfile.clearanceParkOverlapsZone(startPose())
                ? "overlaps zone, off the wall"
                : "CHECK WALL_CLEARANCE_IN");
        telemetry.addData("Battery", "%.2f V  Shoot plan: %.1f s",
                BiobuzzMechanisms.readBatteryVoltage(hardwareMap), AutoProfile.shootSeconds());
        telemetry.addData("Auto time", "%.1f s", opModeIsActive() ? autoTimer.seconds() : 0.0);
        telemetry.addData("Launcher", "%.2f power  %.0f ticks/s", laucher.getPower(), launcherTicksPerSec);
        if (BiobuzzMechanisms.launcherTargetIsSet()) {
            telemetry.addData("Flywheel target", "%.0f ticks/s", BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC);
        } else {
            telemetry.addData("Flywheel target", "UNCALIBRATED peak-hold");
        }
        telemetry.addData("Gate", "%.2f", gate.getPower());
        telemetry.addData("Intake", "%.2f", intake.getPower());
        telemetry.addData("RGB", "%s", indicator.rgbLabel());
        telemetry.addData("RGB2", "%s", indicator.rgb2Label());
        telemetry.addData("Lights", indicator.lightCount());
        telemetry.addData("Pose", "x %.1f in  y %.1f in  h %.1f deg",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
        addExtraTelemetry();
        telemetry.update();
    }

    /** Subclasses add driver-station lines. Simple leaves this empty. */
    protected void addExtraTelemetry() {
    }
}
