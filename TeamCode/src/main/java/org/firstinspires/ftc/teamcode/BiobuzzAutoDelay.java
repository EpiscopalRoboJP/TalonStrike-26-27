package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Delay autonomous: start on the far wall opposite the audience, sit in rainbow
 * lights for 15 s, fire one volley, then park in the red loading zone.
 *
 * The wait is the whole delay. Nothing moves until the volley, and the volley is
 * taken from the start pose, so the only drive is the park. That park is one
 * straight leg down into the top of the red loading zone: it stays above the
 * hive, so it needs no interim waypoint, and a single leg never stops and
 * re-accelerates the way two axis-aligned legs would. Roughly 15 s wait +
 * 10.5 s volley + 3 s park, so it is parked around 28 s.
 *
 * Aim comes from the same SHOOT_FORWARD_TILES, SHOOT_LEFT_TILES, and
 * SHOOT_HEADING_OFFSET_DEG fields as the other routes. Tune those against this
 * start if the far-wall angle needs it.
 */
@Autonomous(name = "Delay", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoDelay extends BiobuzzAutoBase {
    @Override
    protected Pose2d startPose() {
        return AutoProfile.startOtherWall();
    }

    @Override
    protected void runAuto() {
        Pose2d start = startPose();
        Actions.runBlocking(new SequentialAction(
                holdWithRainbow(AutoProfile.DELAY_SECONDS),
                driveTo(AutoProfile.shootPose(start), "approach", false, true, false),
                shoot("shoot", AutoProfile.DELAY_SHOOT_CUTOFF_SECONDS),
                driveTo(AutoProfile.parkBackoffPose(start), "park", true, true, false)
        ));
    }
}
