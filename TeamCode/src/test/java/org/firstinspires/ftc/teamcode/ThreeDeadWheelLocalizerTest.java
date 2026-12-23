package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.Twist2dDual;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class ThreeDeadWheelLocalizerTest {
    private static final double EPS = 1e-9;

    @Test
    public void usesIndependentScalesForPodDistanceAndSpeed() {
        Twist2dDual<Time> twist = measure(500, 500, -500, 1000, 1000, -1000);

        assertEquals(0.5, twist.value().line.x, EPS);
        assertEquals(-1.0, twist.value().line.y, EPS);
        assertEquals(1.0, twist.velocity().value().linearVel.x, EPS);
        assertEquals(-2.0, twist.velocity().value().linearVel.y, EPS);
    }

    @Test
    public void removesRawPerpendicularRotationBeforeScaling() {
        Twist2dDual<Time> twist = measure(300, -200, -400, 600, -400, -800);

        assertEquals(0.0, twist.value().line.x, EPS);
        assertEquals(0.0, twist.value().line.y, EPS);
        assertEquals(0.1, twist.value().angle, EPS);
        assertEquals(0.0, twist.velocity().value().linearVel.x, EPS);
        assertEquals(0.0, twist.velocity().value().linearVel.y, EPS);
        assertEquals(0.2, twist.velocity().value().angVel, EPS);
    }

    private static Twist2dDual<Time> measure(int par0, int par1, int perp,
            int par0Speed, int par1Speed, int perpSpeed) {
        ThreeDeadWheelLocalizer.Params offsets = new ThreeDeadWheelLocalizer.Params();
        offsets.par0YTicks = 3000;
        offsets.par1YTicks = -2000;
        offsets.perpXTicks = -4000;
        return ThreeDeadWheelLocalizer.wheelTwist(offsets, 0.001, 0.002,
                new DualNum<>(new double[]{par0, par0Speed}),
                new DualNum<>(new double[]{par1, par1Speed}),
                new DualNum<>(new double[]{perp, perpSpeed}));
    }
}
