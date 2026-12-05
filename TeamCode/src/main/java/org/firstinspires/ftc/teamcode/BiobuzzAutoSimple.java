package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Simple autonomous: shoot the preload, leave the audience wall, then park in
 * the red loading zone. No A1 sweep and no second volley.
 *
 * Start on the red side, touching the audience wall, facing the audience.
 * Position comes from the three dead-wheel pods on FL, BR, and BL.
 *
 * Once parked, BiobuzzAutoBase holds party lights until the 30 s mark.
 */
@Autonomous(name = "Simple", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoSimple extends BiobuzzAutoBase {
    @Override
    protected void runAuto() {
        Actions.runBlocking(new SequentialAction(
                driveTo(AutoProfile.shootPose(), "approach", false, true, false),
                shoot("shoot"),
                driveTo(AutoProfile.afterLeftPose(), "off wall", false, true, false),
                driveTo(AutoProfile.parkSafeApproachPose(), "park", false, true, false),
                driveTo(AutoProfile.parkLanePose(), "park", false, true, false),
                driveTo(AutoProfile.fullParkPose(), "park", false, true, false),
                driveTo(AutoProfile.parkBackoffPose(), "park", true, true, false)
        ));
    }
}
