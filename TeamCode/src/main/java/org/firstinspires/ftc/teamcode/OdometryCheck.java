package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Straight, strafe, and 180 degree checks for the three dead wheels.
 * Does not write pod offsets or the hub tuning file.
 *
 * Place the robot on a mark, facing +X (toward blue), then press one button.
 * The pose is zeroed when the motion starts, so reposition to the mark first.
 * The 48 inch length matches the Road Runner push-test distance. It is a check
 * length, not a measured scale.
 */
@TeleOp(name = "Odometry Check", group = "TeamCode")
public class OdometryCheck extends LinearOpMode {
    private static final double CHECK_INCHES = 48.0;

    private MecanumDrive drive;
    private boolean lastA;
    private boolean lastB;
    private boolean lastRight;
    private String lastCheck = "none";
    private double errorX;
    private double errorY;
    private double errorHeadingDeg;

    @Override
    public void runOpMode() {
        AutoTuningStore.loadOnce();
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        while (opModeInInit()) {
            paint("init");
        }
        if (!opModeIsActive()) {
            return;
        }

        while (opModeIsActive()) {
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            boolean right = gamepad1.dpad_right;
            if (a && !lastA) {
                runCheck("straight 48 in", new Vector2d(CHECK_INCHES, 0), 0.0);
            } else if (right && !lastRight) {
                runCheck("strafe 48 in", new Vector2d(0, CHECK_INCHES), 0.0);
            } else if (b && !lastB) {
                runCheck("turn 180", null, Math.PI);
            }
            lastA = a;
            lastB = b;
            lastRight = right;
            paint("ready");
        }
    }

    private void runCheck(String name, Vector2d translation, double turnRadians) {
        Pose2d zero = new Pose2d(0, 0, 0);
        drive.localizer.setPose(zero);
        drive.settleEndpoints = false;
        Action action;
        if (translation == null) {
            action = drive.actionBuilder(zero).turn(turnRadians).build();
        } else {
            action = drive.actionBuilder(zero).strafeTo(translation).build();
        }
        Actions.runBlocking(action);

        Pose2d pose = drive.localizer.getPose();
        double expectedX = translation == null ? 0.0 : translation.x;
        double expectedY = translation == null ? 0.0 : translation.y;
        double expectedHeading = turnRadians;
        errorX = pose.position.x - expectedX;
        errorY = pose.position.y - expectedY;
        errorHeadingDeg = Math.toDegrees(wrap(pose.heading.toDouble() - expectedHeading));
        lastCheck = name;
    }

    private void paint(String state) {
        ThreeDeadWheelLocalizer.Params pods = ThreeDeadWheelLocalizer.PARAMS;
        MecanumDrive.Params driveParams = MecanumDrive.PARAMS;
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("State", state);
        telemetry.addData("Last check", lastCheck);
        telemetry.addData("Error", "x %.2f in  y %.2f in  h %.2f deg", errorX, errorY, errorHeadingDeg);
        telemetry.addData("Pose", "x %.2f  y %.2f  h %.1f deg",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
        telemetry.addData("Hub tuning", AutoTuningStore.statusLabel());
        telemetry.addData("inPerTick", driveParams.inPerTick);
        telemetry.addData("lateralInPerTick", driveParams.lateralInPerTick);
        telemetry.addData("trackWidthTicks", driveParams.trackWidthTicks);
        telemetry.addData("par0YTicks", pods.par0YTicks);
        telemetry.addData("par1YTicks", pods.par1YTicks);
        telemetry.addData("perpXTicks", pods.perpXTicks);
        telemetry.addLine("Code pod offsets are placeholders. A saved hub file wins after restart.");
        telemetry.addLine("This OpMode does not save. Do not type a guessed offset over the hub file.");
        telemetry.addLine("Straight length wrong: ForwardPushTest, then inPerTick.");
        telemetry.addLine("Strafe length wrong: LateralRampLogger, then lateralInPerTick.");
        telemetry.addLine("180 leaves an x/y shift: AngularRampLogger, then save that result.");
        telemetry.addLine("A: straight 48 in toward blue. Dpad right: strafe 48 in toward +Y.");
        telemetry.addLine("B: turn 180. Reposition to the mark before each button.");
        telemetry.update();
    }

    private static double wrap(double delta) {
        while (delta > Math.PI) {
            delta -= 2.0 * Math.PI;
        }
        while (delta < -Math.PI) {
            delta += 2.0 * Math.PI;
        }
        return delta;
    }
}
