package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;

import org.junit.Assert;
import org.junit.Test;

public class ParkRouteTest {
    @Test
    public void d1GoesUpHalfATileThenRightIntoTheBlueZone() {
        Pose2d start = AutoProfile.parkStartD1();
        Pose2d lifted = AutoProfile.parkHalfTilePose(start);
        Pose2d parked = AutoProfile.parkInZonePose(start);

        Assert.assertEquals(12.0, start.position.x, 1e-9);
        Assert.assertEquals(-60.0, start.position.y, 1e-9);
        Assert.assertEquals(Math.PI / 2.0, start.heading.toDouble(), 1e-9);
        Assert.assertEquals(12.0, lifted.position.x, 1e-9);
        Assert.assertEquals(-48.0, lifted.position.y, 1e-9);
        Assert.assertEquals(60.0, parked.position.x, 1e-9);
        Assert.assertEquals(-48.0, parked.position.y, 1e-9);
        Assert.assertTrue(AutoProfile.parkInZoneOverlaps(start));
    }

    @Test
    public void c6LeavesTheFarWallThenRightIntoTheRedZone() {
        Pose2d start = AutoProfile.parkStartC6();
        Pose2d lifted = AutoProfile.parkHalfTilePose(start);
        Pose2d parked = AutoProfile.parkInZonePose(start);

        Assert.assertEquals(-12.0, start.position.x, 1e-9);
        Assert.assertEquals(60.0, start.position.y, 1e-9);
        Assert.assertEquals(-Math.PI / 2.0, start.heading.toDouble(), 1e-9);
        Assert.assertEquals(-12.0, lifted.position.x, 1e-9);
        Assert.assertEquals(48.0, lifted.position.y, 1e-9);
        Assert.assertEquals(-60.0, parked.position.x, 1e-9);
        Assert.assertEquals(48.0, parked.position.y, 1e-9);
        Assert.assertTrue(AutoProfile.parkInZoneOverlaps(start));
    }
}
