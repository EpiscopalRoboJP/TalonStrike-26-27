package org.firstinspires.ftc.teamcode;

import android.util.Log;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.vision.PollenPracticeRecorder;
import org.firstinspires.ftc.vision.VisionPortal;

import java.io.File;

/** Driver-held, bounded slow rotation. Records actual gate motion, including coast. */
@TeleOp(name = "Gate Motion Test", group = "Bench")
public final class GateMotionTest extends LinearOpMode {
    @Override public void runOpMode() {
        CRServo gate = hardwareMap.get(CRServo.class, "Gate");
        gate.setPower(0);
        File folder = AppUtil.getInstance().getSettingsFile("gate_motion_" + System.currentTimeMillis());
        PollenPracticeRecorder recorder = new PollenPracticeRecorder(folder, true);
        VisionPortal portal = null;
        try {
            portal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(new Size(1280, 720))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(recorder).build();
            telemetry.addLine("Empty bay. GP2 hold Up or Down, release to stop. 12 s maximum.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;
            recorder.start();
            double power = 0;
            long deadline = 0;
            boolean armed = false;
            while (opModeIsActive()) {
                boolean up = gamepad2.dpad_up;
                boolean down = gamepad2.dpad_down;
                long now = System.nanoTime();
                boolean ready = portal.getCameraState() == VisionPortal.CameraState.STREAMING
                        && recorder.saved() > 0 && folder.getName().equals(recorder.status());
                if (!up && !down) {
                    armed = ready;
                    deadline = 0;
                } else if (!ready || up == down || (deadline != 0 && now >= deadline)
                        || (power != 0 && up != (power > 0))) {
                    armed = false;
                }
                double next = armed && up != down ? (up ? .16 : -.16) : 0;
                if (next != power) {
                    gate.setPower(next);
                    power = next;
                    deadline = now + 12_000_000_000L;
                    Log.i("GateMotion", folder.getName() + " " + System.nanoTime() + " " + power);
                }
                telemetry.addData("Session", recorder.status());
                telemetry.addData("Frames", recorder.saved());
                telemetry.addData("Gate", "%.2f", power);
                telemetry.addLine("GP2 hold Up / Down. Release to stop and rearm.");
                telemetry.update();
                sleep(10);
            }
        } finally {
            gate.setPower(0);
            recorder.close();
            if (portal != null) portal.close();
        }
    }
}
