package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Push the robot sideways a measured distance and read the strafe scale.
 *
 * Road Runner's own LateralPushTest refuses to run when dead wheels are
 * configured, and this robot localizes on the FL, BR, and BL pods. The BL pod is
 * the perpendicular pod, so it measures sideways travel directly and is the only
 * encoder this needs.
 *
 * Steps:
 * 1. Put the robot on carpet with clear space to one side.
 * 2. Run this op mode, press start, then push it sideways exactly PUSH_DISTANCE_IN.
 * 3. Type the distance you actually pushed into PUSH_DISTANCE_IN.
 * 4. Copy lateralInPerTick into MecanumDrive.Params, or set it live in Dashboard.
 *
 * Motors are set to FLOAT so pushing rolls rather than skids.
 */
@Config
@TeleOp(name = "LateralPushTuner", group = "quickstart")
public class LateralPushTuner extends LinearOpMode {
    public static double PUSH_DISTANCE_IN = 48.0;

    // Perpendicular pod is the BL port, matching ThreeDeadWheelLocalizer.
    private static final String PERP_MOTOR = "BL";
    private static final String PAR0_MOTOR = "FL";
    private static final String PAR1_MOTOR = "BR";

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotorEx perp = hardwareMap.get(DcMotorEx.class, PERP_MOTOR);
        DcMotorEx par0 = hardwareMap.get(DcMotorEx.class, PAR0_MOTOR);
        DcMotorEx par1 = hardwareMap.get(DcMotorEx.class, PAR1_MOTOR);

        for (DcMotorEx motor : new DcMotorEx[] {perp, par0, par1}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0.0);
        }

        telemetry.addLine("Push the robot sideways PUSH_DISTANCE_IN, then read the scale.");
        telemetry.addData("PUSH_DISTANCE_IN", PUSH_DISTANCE_IN);
        telemetry.addLine("Press start to zero the pods.");
        telemetry.update();
        waitForStart();

        int perpStart = perp.getCurrentPosition();
        int par0Start = par0.getCurrentPosition();
        int par1Start = par1.getCurrentPosition();

        while (opModeIsActive()) {
            int perpTicks = perp.getCurrentPosition() - perpStart;
            int parTicks = ((par0.getCurrentPosition() - par0Start)
                    + (par1.getCurrentPosition() - par1Start)) / 2;

            double lateralInPerTick = Math.abs(perpTicks) < 1
                    ? 0.0
                    : PUSH_DISTANCE_IN / Math.abs(perpTicks);
            double forwardInPerTick = Math.abs(parTicks) < 1
                    ? 0.0
                    : PUSH_DISTANCE_IN / Math.abs(parTicks);

            telemetry.addData("Perp ticks (strafe)", perpTicks);
            telemetry.addData("Par ticks (forward)", parTicks);
            telemetry.addData("lateralInPerTick", "%.10f", lateralInPerTick);
            telemetry.addData("inPerTick (sanity)", "%.10f", forwardInPerTick);
            telemetry.addData("PUSH_DISTANCE_IN", PUSH_DISTANCE_IN);
            telemetry.addLine();
            telemetry.addLine("Strafe the robot, then type the real distance above.");
            telemetry.addLine("A mostly sideways push should grow Perp ticks only.");
            telemetry.update();
        }

        for (DcMotorEx motor : new DcMotorEx[] {perp, par0, par1}) {
            motor.setPower(0.0);
        }
    }
}
