package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Simple autonomous: shoot the preload, leave the audience wall, then park in
 * the red loading zone. No A1 sweep and no second volley.
 *
 * This is the original BiobuzzAuto route: back to the shot spot, volley, tuck
 * toward the red wall, back up the park lane, strafe into the loading zone,
 * then back off the wall so it is not touching.
 *
 * Place the robot on the red side, touching the audience wall, facing the
 * audience. Position comes from the three dead-wheel pods on FL, BR, and BL.
 * Flywheel, intake, and gate timing live in BiobuzzMechanisms, shared with
 * teleop. The launcher and intake stay on while the gate ticks forward and
 * reverses on the alternate ticks.
 *
 * Once parked, BiobuzzAutoBase holds party lights until the 30 s mark.
 */
@Autonomous(name = "BiobuzzAuto", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAuto extends BiobuzzAutoBase {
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
