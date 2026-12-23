package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Simple", group = "TeamCode", preselectTeleOp = "BiobuzzTeleop")
public class BiobuzzAutoSimple extends BiobuzzAutoBase {
    @Override
    protected CycleRoute.Mode mode() {
        return CycleRoute.Mode.SIMPLE;
    }
}
