package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Park only. From the center of D1 or C6 the checked route pulls farther onto
 * the field and parks in the loading zone on that side, clear of the wall.
 *
 * D1 faces away from the audience, so forward is up-field and right is toward
 * the blue wall. That run parks in the blue loading zone. C6 is the same
 * placement rotated 180 degrees: the robot faces the audience, forward leaves
 * the far wall, and right is toward the red wall. That run parks in the red
 * loading zone.
 *
 * On Init, A selects D1 and B selects C6. D1 is the default. Put the robot
 * center on the center of the chosen tile before Start.
 */
@Autonomous(name = "Park", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoPark extends BiobuzzAutoBase {
    private boolean startC6;

    @Override
    protected void onInitLoop() {
        if (gamepad1.a) {
            startC6 = false;
        } else if (gamepad1.b) {
            startC6 = true;
        }
    }

    @Override
    protected boolean blueSide() {
        return !startC6;
    }

    @Override
    protected CycleRoute.Mode mode() {
        return CycleRoute.Mode.PARK;
    }
}
