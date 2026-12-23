package org.firstinspires.ftc.teamcode;

import org.junit.Assert;
import org.junit.Test;

import java.util.List;

public class GateServoAxisTest {
    @Test
    public void defaultMappingIsAFullTurn() {
        GateServoAxis axis = new GateServoAxis();
        Assert.assertEquals(0.5, axis.positionForAngle(0.0), 1e-9);
        Assert.assertEquals(0.75, axis.positionForAngle(90.0), 1e-9);
        Assert.assertEquals(0.0, axis.positionForAngle(-180.0), 1e-9);
        Assert.assertEquals(1.0, axis.positionForAngle(180.0), 1e-9);
        Assert.assertEquals(90.0, axis.angleForPosition(0.75), 1e-9);
    }

    @Test
    public void directionFlipsPosition() {
        GateServoAxis axis = new GateServoAxis(new GateServoAxis.Config(0.5, 360.0, -1, 0.0, 1.0));
        Assert.assertEquals(0.25, axis.positionForAngle(90.0), 1e-9);
        Assert.assertEquals(90.0, axis.angleForPosition(0.25), 1e-9);
    }

    @Test
    public void angleClampsToPositionLimits() {
        GateServoAxis axis = new GateServoAxis(new GateServoAxis.Config(0.0, 360.0, 1, 0.0, 0.5));
        Assert.assertEquals(0.0, axis.minAngleDeg(), 1e-9);
        Assert.assertEquals(180.0, axis.maxAngleDeg(), 1e-9);
        Assert.assertEquals(0.5, axis.positionForAngle(270.0), 1e-9);
        Assert.assertEquals(180.0, axis.clampAngle(270.0), 1e-9);
    }

    @Test
    public void bothDirectionSweepCoversEndpointsOncePerLeg() {
        GateServoAxis axis = new GateServoAxis();
        List<GateServoAxis.SweepPose> poses = axis.sweep(10.0, true);
        Assert.assertEquals(73, poses.size());
        Assert.assertEquals(-180.0, poses.get(0).angleDeg, 1e-9);
        Assert.assertEquals("fwd", poses.get(0).leg);
        Assert.assertEquals(180.0, poses.get(36).angleDeg, 1e-9);
        Assert.assertEquals("fwd", poses.get(36).leg);
        Assert.assertEquals(170.0, poses.get(37).angleDeg, 1e-9);
        Assert.assertEquals("rev", poses.get(37).leg);
        Assert.assertEquals(-180.0, poses.get(72).angleDeg, 1e-9);
        Assert.assertEquals("rev", poses.get(72).leg);
    }

    @Test
    public void sweepIncludesTopWhenRangeIsNotAMultipleOfStep() {
        GateServoAxis axis = new GateServoAxis(new GateServoAxis.Config(0.0, 360.0, 1, 0.0, 0.5));
        List<GateServoAxis.SweepPose> poses = axis.sweep(40.0, false);
        Assert.assertEquals(0.0, poses.get(0).angleDeg, 1e-9);
        Assert.assertEquals(40.0, poses.get(1).angleDeg, 1e-9);
        Assert.assertEquals(80.0, poses.get(2).angleDeg, 1e-9);
        Assert.assertEquals(120.0, poses.get(3).angleDeg, 1e-9);
        Assert.assertEquals(180.0, poses.get(poses.size() - 1).angleDeg, 1e-9);
    }

    @Test
    public void wrapHelpersNormalizeAngles() {
        Assert.assertEquals(350.0, GateServoAxis.wrap360(-10.0), 1e-9);
        Assert.assertEquals(0.0, GateServoAxis.wrap360(360.0), 1e-9);
        Assert.assertEquals(-170.0, GateServoAxis.wrapSigned(190.0), 1e-9);
        Assert.assertEquals(180.0, GateServoAxis.wrapSigned(-180.0), 1e-9);
    }
}
