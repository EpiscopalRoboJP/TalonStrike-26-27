package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Cycle (test)", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoCycle extends BiobuzzAutoBase {
    @Override
    protected CycleRoute.Mode mode() {
        return CycleRoute.Mode.CYCLE;
    }
}
