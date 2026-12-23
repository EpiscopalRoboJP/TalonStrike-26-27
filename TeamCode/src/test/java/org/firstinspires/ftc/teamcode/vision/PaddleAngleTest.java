package org.firstinspires.ftc.teamcode.vision;

import org.junit.Assert;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;

/**
 * Same angle cases as vision/test_paddle_angle.py.
 */
public class PaddleAngleTest {
    @Test
    public void hsvMatchesTheOpenCvSpots() {
        Assert.assertArrayEquals(new int[] {0, 255, 255}, PaddleAngle.bgrToHsv(0, 0, 255));
        Assert.assertArrayEquals(new int[] {120, 255, 255}, PaddleAngle.bgrToHsv(255, 0, 0));
        Assert.assertArrayEquals(new int[] {60, 255, 255}, PaddleAngle.bgrToHsv(0, 255, 0));
        Assert.assertArrayEquals(new int[] {0, 0, 10}, PaddleAngle.bgrToHsv(10, 10, 10));
        Assert.assertArrayEquals(new int[] {122, 217, 200}, PaddleAngle.bgrToHsv(200, 30, 40));
    }

    @Test
    public void classifyPrimaryColors() {
        PaddleCalibration cal = PaddleCalibration.baseline();
        Assert.assertEquals("red", PaddleAngle.classify(0, 200, 200, cal));
        Assert.assertEquals("red", PaddleAngle.classify(175, 200, 200, cal));
        Assert.assertEquals("blue", PaddleAngle.classify(110, 200, 200, cal));
        Assert.assertEquals("black", PaddleAngle.classify(0, 10, 20, cal));
        Assert.assertNull(PaddleAngle.classify(60, 200, 200, cal));
        Assert.assertNull(PaddleAngle.classify(0, 10, 200, cal));
    }

    @Test
    public void matchingOutlineIsThatFacesCenter() {
        PaddleCalibration cal = unit();
        Assert.assertEquals(0.0, outline(cal, "red").angleDeg, 0.05);
        Assert.assertEquals(120.0, outline(cal, "black").angleDeg, 0.05);
        Assert.assertEquals(240.0, outline(cal, "blue").angleDeg, 0.05);
    }

    @Test
    public void widerTopIsAPositiveTurn() {
        PaddleCalibration cal = unit();
        double[] delta = PaddleAngle.perspectiveDelta(
                cal.refTop * 1.3,
                cal.refBottom * 0.75,
                cal.refHeight * 0.72,
                cal.refTop,
                cal.refBottom,
                cal.refHeight,
                cal.keystoneDeadzone,
                1);
        Assert.assertTrue(delta[0] > 8.0);
        Assert.assertTrue(delta[1] > 8.0);
        PaddleAngle.Estimate result = PaddleAngle.estimateFaces(Collections.singletonList(
                new PaddleAngle.Face("red", cal.refTop * 1.3, cal.refBottom * 0.75, cal.refHeight * 0.72, 15000)),
                cal,
                false);
        Assert.assertEquals(delta[0], result.angleDeg, 0.05);
    }

    @Test
    public void visibleNeighborPicksTheSide() {
        PaddleCalibration cal = unit();
        PaddleAngle.Face black = new PaddleAngle.Face("black", 200, 200, 110, 20000);
        PaddleAngle.Face blue = new PaddleAngle.Face("blue", 170, 180, 70, 8000, false, true);
        PaddleAngle.Estimate towardBlue = PaddleAngle.estimateFaces(Arrays.asList(black, blue), cal, false);
        Assert.assertTrue(towardBlue.angleDeg > 120.0);
        Assert.assertTrue(towardBlue.angleDeg < 200.0);
        PaddleAngle.Face red = new PaddleAngle.Face("red", 170, 180, 70, 8000, false, true);
        PaddleAngle.Estimate towardRed = PaddleAngle.estimateFaces(Arrays.asList(black, red), cal, false);
        Assert.assertTrue(towardRed.angleDeg > 40.0);
        Assert.assertTrue(towardRed.angleDeg < 120.0);
    }

    @Test
    public void emptyViewIsInvalid() {
        PaddleAngle.Estimate result = PaddleAngle.estimateFaces(Collections.<PaddleAngle.Face>emptyList(), unit(), false);
        Assert.assertFalse(result.valid());
        Assert.assertEquals(0.0, result.confidence, 0.0);
    }

    @Test
    public void correctionInterpolatesBetweenLockedPoses() {
        PaddleCalibration cal = unit();
        cal.samples.add(sample(0, 0));
        cal.samples.add(sample(130, 120));
        cal.samples.add(sample(240, 240));
        double[] adjusted = PaddleAngle.correctedAngle(60, cal);
        Assert.assertEquals(65.0, adjusted[0], 1e-4);
        Assert.assertEquals(1.0, adjusted[1], 0.0);
        cal.samples.remove(2);
        double[] unchanged = PaddleAngle.correctedAngle(60, cal);
        Assert.assertEquals(60.0, unchanged[0], 1e-4);
        Assert.assertEquals(0.0, unchanged[1], 0.0);
    }

    @Test
    public void baselineBoxAndRedBuffer() {
        int[] bounds = PaddleCalibration.baseline().bounds(640, 360);
        Assert.assertArrayEquals(new int[] {115, 0, 410, 252}, bounds);

        PaddleCalibration cal = unit();
        cal.roiX = 0;
        cal.roiY = 0;
        cal.roiW = 1;
        cal.roiH = 1;
        byte[] bgr = new byte[4 * 2 * 3];
        for (int i = 0; i < 8; i++) {
            bgr[i * 3] = 0;
            bgr[i * 3 + 1] = 0;
            bgr[i * 3 + 2] = (byte) 255;
        }
        PaddleAngle.View view = PaddleAngle.measure(bgr, 4, 2, cal);
        Assert.assertEquals(1.0, view.red, 1e-9);
        Assert.assertEquals(0.0, view.black, 1e-9);
        Assert.assertEquals(0.0, view.blue, 1e-9);
        PaddleAngle.Estimate result = PaddleAngle.estimate(view, cal, false);
        Assert.assertTrue(result.valid());
        Assert.assertEquals(0.0, PaddleAngle.wrapSigned(result.angleDeg), 0.05);
    }

    private static PaddleAngle.Estimate outline(PaddleCalibration cal, String color) {
        return PaddleAngle.estimateFaces(Collections.singletonList(
                new PaddleAngle.Face(color, cal.refTop, cal.refBottom, cal.refHeight, 20000)),
                cal,
                false);
    }

    private static PaddleCalibration.Sample sample(double angle, double geometric) {
        PaddleCalibration.Sample sample = new PaddleCalibration.Sample();
        sample.angle = angle;
        sample.geometric = geometric;
        return sample;
    }

    private static PaddleCalibration unit() {
        PaddleCalibration cal = PaddleCalibration.baseline();
        cal.scaleRed = 1.0;
        cal.scaleBlack = 1.0;
        cal.scaleBlue = 1.0;
        cal.neutralXRed = 0;
        cal.neutralXBlack = 0;
        cal.neutralXBlue = 0;
        cal.neutralYRed = 0;
        cal.neutralYBlack = 0;
        cal.neutralYBlue = 0;
        cal.samples.clear();
        return cal;
    }
}
