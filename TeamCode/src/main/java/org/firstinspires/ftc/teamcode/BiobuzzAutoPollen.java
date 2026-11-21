package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.util.ArrayList;
import java.util.List;

/**
 * Full autonomous: shoot the preload, sweep A1's audience wall with the back
 * intake, then park in the red loading zone.
 *
 * Same start as BiobuzzAuto: red side, audience wall, facing the audience.
 * After the volley the robot turns so the back intake faces that wall and bumps
 * along it at half-intake spacing. Stations that would start after the sweep
 * cutoff are skipped. From the last station it backs into the loading zone and
 * rams the red wall, then backs off so it is not touching.
 */
@Autonomous(name = "BiobuzzAutoPollen", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoPollen extends BiobuzzAutoBase {
    @Override
    protected void runAuto() {
        List<Action> steps = new ArrayList<Action>();
        steps.add(driveTo(AutoProfile.shootPose(), "approach", false, true, false));
        steps.add(shoot("shoot"));
        double[] stations = AutoProfile.sweepStationXs();
        for (int i = 0; i < stations.length; i++) {
            steps.add(sweepIfTime(stations[i]));
        }
        steps.add(driveTo(AutoProfile.afterLeftPose(), "off wall", false, false, false));
        steps.add(driveTo(AutoProfile.parkSafeApproachPose(), "park", false, true, false));
        steps.add(driveTo(AutoProfile.parkLanePose(), "park", false, true, false));
        steps.add(driveTo(AutoProfile.fullParkPose(), "park", false, true, false));
        steps.add(driveTo(AutoProfile.parkBackoffPose(), "park", true, true, false));
        Actions.runBlocking(new SequentialAction(steps));
    }
}
