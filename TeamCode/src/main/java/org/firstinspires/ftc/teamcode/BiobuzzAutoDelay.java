package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Delay", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoDelay extends BiobuzzAutoBase {
    @Override
    protected CycleRoute.Mode mode() {
        return CycleRoute.Mode.DELAY;
    }
}
