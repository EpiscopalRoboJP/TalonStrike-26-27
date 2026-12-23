package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Shows the launcher encoder while the shared flywheel controller runs.
 * Does not write LAUNCHER_TARGET_TICKS_PER_SEC. Copy a stable ticks/s value
 * from a shot that hits the upward cell. Leave the target at 0 until then.
 */
@TeleOp(name = "Launcher Velocity Check", group = "TeamCode")
public class LauncherVelocityCheck extends LinearOpMode {
    private DcMotorEx laucher;
    private final FlywheelController controller = new FlywheelController();

    @Override
    public void runOpMode() {
        AutoTuningStore.loadOnce();
        laucher = hardwareMap.get(DcMotorEx.class, "Laucher");
        laucher.setDirection(DcMotor.Direction.FORWARD);
        laucher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        laucher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        laucher.setPower(0);

        while (opModeInInit()) {
            paint(new FlywheelController.Output(0, false,
                    Math.max(0.0, BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC),
                    -1, false, true, "idle"), 0.0);
            sleep(20);
        }
        if (!opModeIsActive()) {
            laucher.setPower(0);
            return;
        }

        while (opModeIsActive()) {
            boolean running = gamepad1.a;
            double ticks = 0.0;
            boolean encoderValid = true;
            try {
                ticks = Math.abs(laucher.getVelocity());
                encoderValid = Double.isFinite(ticks);
            } catch (RuntimeException exception) {
                encoderValid = false;
            }
            double voltage = BiobuzzMechanisms.readBatteryVoltage(hardwareMap);
            FlywheelController.Output output = controller.update(System.nanoTime(),
                    running, ticks, encoderValid, voltage, 0L, -1);
            laucher.setPower(output.power);
            paint(output, ticks);
            sleep(20);
        }
        laucher.setPower(0);
        controller.reset();
    }

    private void paint(FlywheelController.Output output, double ticks) {
        telemetry.addData("Hold A", "run launcher");
        telemetry.addData("Power", "%.2f", output.power);
        telemetry.addData("Ticks/s", "%.0f", ticks);
        telemetry.addData("Ready", output.ready);
        telemetry.addData("Controller", "%s  target %.0f", output.mode, output.target);
        if (BiobuzzMechanisms.launcherTargetIsSet()) {
            telemetry.addData("Target", "%.0f band %.0f%%",
                    BiobuzzMechanisms.LAUNCHER_TARGET_TICKS_PER_SEC,
                    BiobuzzMechanisms.LAUNCHER_TARGET_BAND * 100.0);
        } else {
            telemetry.addData("Target", "UNCALIBRATED (0). Using peak-hold.");
        }
        telemetry.addLine("This OpMode does not save.");
        telemetry.addLine("Shoot at the upward cell with the physical paddle.");
        telemetry.addLine("When hits repeat, copy ticks/s into LAUNCHER_TARGET_TICKS_PER_SEC.");
        telemetry.addLine("Leave 0 until that number comes from this robot.");
        telemetry.update();
    }
}
