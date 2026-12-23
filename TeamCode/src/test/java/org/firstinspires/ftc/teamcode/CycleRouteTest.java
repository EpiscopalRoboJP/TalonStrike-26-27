package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;

import org.junit.Assert;
import org.junit.Test;

import java.util.List;

public class CycleRouteTest {
    @Test
    public void everyModeHasAClearanceParkFromItsStartAndPlannedStops() {
        for (boolean blue : new boolean[]{false, true}) {
            for (CycleRoute.Mode mode : CycleRoute.Mode.values()) {
                Pose2d start = CycleRoute.start(mode, blue);
                CycleRoute route = new CycleRoute(mode, blue, start);
                double side = blue ? 1 : -1;
                Pose2d parked = CycleRoute.end(start, route.park(start));
                Assert.assertEquals(side * 60, parked.position.x, 0.001);
                Assert.assertTrue(Math.abs(parked.position.y + side * 36) < 20.5);
                if (mode == CycleRoute.Mode.PARK) {
                    continue;
                }
                Pose2d at = CycleRoute.end(start, route.shot(start, route.firstShot()));
                Assert.assertTrue(CycleRoute.atPose(at, route.firstShot()));
                Assert.assertFalse(route.park(at).isEmpty());
                for (CycleRoute.Pickup pickup : route.pickups()) {
                    Pose2d setup = CycleRoute.end(at, route.lineup(at, pickup));
                    Pose2d cap = CycleRoute.end(setup, route.push(setup, pickup));
                    Assert.assertFalse(route.park(cap).isEmpty());
                    at = CycleRoute.end(cap, route.retract(cap));
                }
            }
        }
    }

    @Test
    public void clearDirectParkUsesFewerStops() {
        for (boolean blue : new boolean[]{false, true}) {
            double sign = blue ? -1 : 1;
            CycleRoute route = new CycleRoute(blue, CycleRoute.start(blue));
            Pose2d from = new Pose2d(sign * -46, sign * 10, sign * Math.PI / 2);
            List<CycleRoute.Step> park = route.park(from);
            Assert.assertEquals(1, park.size());
            Pose2d end = CycleRoute.end(from, park);
            Assert.assertEquals(sign * -60, end.position.x, 0.001);
            Assert.assertEquals(sign * 36, end.position.y, 0.001);
        }
    }

    @Test
    public void delayParksOnTheFarSideOfHive() {
        for (boolean blue : new boolean[]{false, true}) {
            Pose2d start = CycleRoute.start(CycleRoute.Mode.DELAY, blue);
            CycleRoute route = new CycleRoute(CycleRoute.Mode.DELAY, blue, start);
            Assert.assertEquals(1, route.park(route.firstShot()).size());
        }
    }

    @Test
    public void shakeReturnsToShotAndRejectsUnsafePaths() {
        CycleRoute route = new CycleRoute(false, CycleRoute.start(false));
        Pose2d shot = route.firstShot();
        List<CycleRoute.Step> shake = route.recoveryShake(shot);
        Assert.assertEquals(2, shake.size());
        Assert.assertEquals(2, shake.get(0).to.position.minus(shot.position).norm(), 0.001);
        assertNoTurn(shake);
        Assert.assertTrue(CycleRoute.atPose(CycleRoute.end(shot, shake), shot));
        Assert.assertTrue(route.recoveryShake(new Pose2d(-63, -63, Math.PI / 2)).isEmpty());
    }

    @Test
    public void shotFacesTheHiveAndTheFirstPickupDoesNotSpin() {
        CycleRoute red = new CycleRoute(false, CycleRoute.start(false));
        Assert.assertEquals(0.0, wrap(CycleRoute.start(false).heading.toDouble() - Math.PI / 2.0), 1e-9);
        Assert.assertEquals(0.0, wrap(red.firstShot().heading.toDouble() - Math.PI / 2.0), 1e-9);
        Assert.assertEquals(0.0, wrap(red.secondShot().heading.toDouble() - red.firstShot().heading.toDouble()),
                1e-9);
        assertNoTurn(red.shot(CycleRoute.start(false), red.firstShot()));
        Assert.assertEquals(4, red.pickups().size());
        for (CycleRoute.Pickup pickup : red.pickups()) {
            List<CycleRoute.Step> lineup = red.lineup(red.firstShot(), pickup);
            assertNoTurn(lineup);
            Pose2d setup = CycleRoute.end(red.firstShot(), lineup);
            Assert.assertEquals(0.0, wrap(setup.heading.toDouble() - red.firstShot().heading.toDouble()), 1e-6);
        }

        CycleRoute blue = new CycleRoute(true, CycleRoute.start(true));
        Assert.assertEquals(Math.PI, Math.abs(wrap(
                CycleRoute.start(true).heading.toDouble() - CycleRoute.start(false).heading.toDouble())), 1e-9);
        Assert.assertEquals(4, blue.pickups().size());
        assertNoTurn(blue.shot(CycleRoute.start(true), blue.firstShot()));
        for (CycleRoute.Pickup pickup : blue.pickups()) {
            assertNoTurn(blue.lineup(blue.firstShot(), pickup));
        }
    }

    @Test
    public void cornerStationsRamFlushAndTheCenterStaysInTheField() {
        CycleRoute red = new CycleRoute(false, CycleRoute.start(false));
        CycleFootprint body = new CycleFootprint(0.0);
        int cornerRams = 0;
        boolean sawOpenStation = false;
        for (CycleRoute.Pickup pickup : red.pickups()) {
            Pose2d setup = CycleRoute.end(red.firstShot(), red.lineup(red.firstShot(), pickup));
            Pose2d ram = CycleRoute.end(setup, red.push(setup, pickup));
            double heading = ram.heading.toDouble();
            Assert.assertTrue(ram.position.x > -AutoProfile.HALF_FIELD_IN);
            Assert.assertTrue(ram.position.y > -AutoProfile.HALF_FIELD_IN);
            Assert.assertEquals(-AutoProfile.HALF_FIELD_IN,
                    ram.position.y - body.extent(heading, 0, -1), 0.05);
            Assert.assertFalse(body.canTranslate(setup, ram.position.x, ram.position.y, false));
            Assert.assertTrue(body.canTranslate(setup, ram.position.x, ram.position.y, true));
            if (Math.abs(setup.position.x - (-51.875)) < 0.1) {
                sawOpenStation = true;
            }
            if (Math.abs(setup.position.x - (-63.0)) < 0.05) {
                cornerRams++;
                Assert.assertEquals(-AutoProfile.HALF_FIELD_IN,
                        ram.position.x - body.extent(heading, -1, 0), 0.05);
                List<CycleRoute.Step> abort = red.park(ram);
                Assert.assertEquals(ram.position.x, abort.get(0).to.position.x, 0.001);
                Assert.assertTrue(abort.get(0).to.position.y > ram.position.y);
                Pose2d parked = CycleRoute.end(ram, abort);
                double gap = Math.max(CycleFootprint.DRIVE_GAP, AutoProfile.WALL_CLEARANCE_IN);
                Assert.assertEquals(-AutoProfile.HALF_FIELD_IN + AutoProfile.ROBOT_IN / 2.0 + gap,
                        parked.position.x, 0.05);
            }
        }
        Assert.assertTrue(sawOpenStation);
        Assert.assertEquals(2, cornerRams);
        Assert.assertFalse(body.canTranslate(new Pose2d(-50, -55, Math.PI / 2), -50, -73, true));
        Assert.assertFalse(body.canTranslate(new Pose2d(-40, 0, Math.PI / 2), 0, 0, true));

        CycleRoute blue = new CycleRoute(true, CycleRoute.start(true));
        int blueCorner = 0;
        for (CycleRoute.Pickup pickup : blue.pickups()) {
            Pose2d setup = CycleRoute.end(blue.firstShot(), blue.lineup(blue.firstShot(), pickup));
            Pose2d ram = CycleRoute.end(setup, blue.push(setup, pickup));
            Assert.assertTrue(ram.position.x < AutoProfile.HALF_FIELD_IN);
            Assert.assertTrue(ram.position.y < AutoProfile.HALF_FIELD_IN);
            if (Math.abs(setup.position.x - 63.0) < 0.05) {
                blueCorner++;
                Assert.assertEquals(AutoProfile.HALF_FIELD_IN, ram.position.y
                        + body.extent(ram.heading.toDouble(), 0, 1), 0.05);
            }
        }
        Assert.assertEquals(2, blueCorner);
    }

    private static void assertNoTurn(List<CycleRoute.Step> steps) {
        for (CycleRoute.Step step : steps) {
            Assert.assertFalse(step.turn);
        }
    }

    private static double wrap(double delta) {
        while (delta > Math.PI) {
            delta -= 2.0 * Math.PI;
        }
        while (delta < -Math.PI) {
            delta += 2.0 * Math.PI;
        }
        return delta;
    }
}
