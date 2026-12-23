package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Full", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoFull extends BiobuzzAutoBase {
    @Override
    protected CycleRoute.Mode mode() {
        return CycleRoute.Mode.FULL;
    }
}
