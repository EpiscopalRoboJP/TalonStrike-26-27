package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Shows the launcher encoder while the flywheel runs at the match power curve.
 * Does not write LAUNCHER_TARGET_TICKS_PER_SEC. Copy a stable ticks/s value
 * from a shot that hits the upward cell. Leave the target at 0 until then.
 */
@TeleOp(name = "Launcher Velocity Check", group = "TeamCode")
public class LauncherVelocityCheck extends LinearOpMode {
    private DcMotorEx laucher;
    private final BiobuzzMechanisms.LauncherSpeedTracker tracker =
            new BiobuzzMechanisms.LauncherSpeedTracker();

    @Override
    public void runOpMode() {
        AutoTuningStore.loadOnce();
        laucher = hardwareMap.get(DcMotorEx.class, "Laucher");
        laucher.setDirection(DcMotor.Direction.FORWARD);
        laucher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        laucher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        laucher.setPower(0);

        while (opModeInInit()) {
            paint(0.0, false);
        }
        if (!opModeIsActive()) {
            laucher.setPower(0);
            return;
        }

        while (opModeIsActive()) {
            double cap = BiobuzzMechanisms.pollenPower(hardwareMap);
            boolean running = gamepad1.a;
            double power = running ? cap : 0.0;
            laucher.setPower(power);
            double ticks = Math.abs(laucher.getVelocity());
            paint(ticks, running && ready(power, cap, ticks));
        }
        laucher.setPower(0);
    }

    private boolean ready(double power, double cap, double ticks) {
        if (BiobuzzMechanisms.launcherTargetIsSet()) {
            double target = BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC;
            double band = Math.max(0.0, BiobuzzMechanisms.LAUNCHER_TARGET_BAND);
            return ticks >= target * (1.0 - band) && ticks <= target * (1.0 + band);
        }
        return tracker.atShootSpeed(power, cap, ticks);
    }

    private void paint(double ticks, boolean ready) {
        telemetry.addData("Hold A", "run launcher");
        telemetry.addData("Power", "%.2f", laucher.getPower());
        telemetry.addData("Ticks/s", "%.0f", ticks);
        telemetry.addData("Ready", ready);
        if (BiobuzzMechanisms.launcherTargetIsSet()) {
            telemetry.addData("Target", "%.0f band %.0f%%",
                    BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC,
                    BiobuzzMechanisms.LAUNCHER_TARGET_BAND * 100.0);
        } else {
            telemetry.addData("Target", "UNCALIBRATED (0). Using peak-hold.");
        }
        telemetry.addLine("This OpMode does not save.");
        telemetry.addLine("Shoot at the upward cell. When hits repeat, copy ticks/s");
        telemetry.addLine("into LAUNCHER_TARGET_TICKS_PER_SEC on the dashboard.");
        telemetry.addLine("Leave 0 until that number comes from this robot.");
        telemetry.update();
    }
}
