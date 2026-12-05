package org.firstinspires.ftc.teamcode.vision;

import org.junit.Assert;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

public class GateAngleTest {
    private final GateEstimateLimits limits = GateEstimateLimits.defaults();
    private final GateMaskThresholds masks = GateMaskThresholds.starting();

    @Test
    public void redWrapsAndBlackIsDarkerThanTheHolder() {
        Assert.assertEquals(GatePaint.RED, GatePixel.classify(255, 0, 0, masks, null));
        Assert.assertEquals(GatePaint.RED, GatePixel.classify(255, 0, 20, masks, null));
        Assert.assertNull(GatePixel.classify(255, 120, 0, masks, null));
        Assert.assertEquals(GatePaint.BLUE, GatePixel.classify(0, 0, 255, masks, null));
        int[] holder = new int[] {200, 200, 200};
        Assert.assertNull(GatePixel.classify(30, 30, 30, masks, null));
        Assert.assertNull(GatePixel.classify(180, 180, 180, masks, holder));
        Assert.assertNull(GatePixel.classify(120, 120, 120, masks, holder));
        Assert.assertNull(GatePixel.classify(40, 40, 40, masks, new int[] {50, 50, 50}));
        Assert.assertNull(GatePixel.classify(40, 0, 0, masks, holder));
        Assert.assertEquals(GatePaint.BLACK, GatePixel.classify(30, 30, 30, masks, holder));
        Assert.assertNull(GatePixel.classify(0, 255, 0, masks, holder));
    }

    @Test
    public void borderPixelIsClippedAndCenterBlobIsAPaddle() {
        GateMaskSummary clipped = new GateMaskSummary(10, 10, 0.02, 0.04);
        clipped.add(0, 5, GatePaint.RED);
        for (int i = 0; i < 20; i++) {
            clipped.add(5, 5, GatePaint.RED);
        }
        Assert.assertTrue(clipped.feature().clipped);
        Assert.assertTrue(Double.isNaN(GateAngleEstimator.estimate(
                clipped.feature(), 1_000L, 1_000L, null, null, 640, 480,
                GateRoi.starting(), masks, limits).angleDeg));

        GateMaskSummary clear = new GateMaskSummary(10, 10, 0.02, 0.04);
        for (int x = 3; x <= 6; x++) {
            for (int y = 3; y <= 6; y++) {
                clear.add(x, y, GatePaint.RED);
            }
        }
        GateFeature feature = clear.feature();
        Assert.assertFalse(feature.clipped);
        Assert.assertEquals(GatePaint.RED, feature.dominant);
        Assert.assertEquals(0.16, feature.redArea, 0.001);
        Assert.assertTrue(feature.centroidX > -0.2 && feature.centroidX < 0.2);
    }

    @Test
    public void coldStartUsesAUniqueLabelAndWrapsNearbyLabels() {
        GateAngleCalibration calibration = covered();
        GatePose pose = GateAngleEstimator.estimate(
                view(GatePaint.RED, 0.50, -0.6),
                1_000_000L,
                1_000_000L,
                calibration,
                null,
                640,
                480,
                calibration.roi(),
                calibration.masks(),
                limits);
        Assert.assertTrue(pose.known());
        Assert.assertEquals(20.0, pose.angleDeg, 0.1);
        Assert.assertEquals(GatePaint.RED, pose.paint);

        GatePose wrapped = GateAngleEstimator.match(
                view(GatePaint.RED, 0.40, 0.01),
                Arrays.asList(
                        new GateAngleSample(350, view(GatePaint.RED, 0.40, 0.0)),
                        new GateAngleSample(10, view(GatePaint.RED, 0.40, 0.02))),
                null,
                limits);
        Assert.assertTrue(wrapped.known());
        Assert.assertTrue(wrapped.angleDeg < 5.0 || wrapped.angleDeg > 355.0);
    }

    @Test
    public void symmetricViewsStayUnknownUntilHistorySeparatesThem() {
        GateFeature shared = view(GatePaint.RED, 0.50, 0.0);
        List<GateAngleSample> pair = Arrays.asList(
                new GateAngleSample(30, shared),
                new GateAngleSample(150, shared));
        GatePose cold = GateAngleEstimator.match(shared, pair, null, limits);
        Assert.assertEquals(GatePose.Kind.AMBIGUOUS, cold.kind);
        Assert.assertTrue(Double.isNaN(cold.angleDeg));

        GatePose continued = GateAngleEstimator.match(shared, pair, GatePose.known(20, GatePaint.RED), limits);
        Assert.assertTrue(continued.known());
        Assert.assertEquals(30.0, continued.angleDeg, 0.1);

        GatePose stillTied = GateAngleEstimator.match(shared, pair, GatePose.known(90, GatePaint.RED), limits);
        Assert.assertEquals(GatePose.Kind.AMBIGUOUS, stillTied.kind);

        GateAngleCalibration calibration = new GateAngleCalibration();
        calibration.setFrame(640, 480);
        calibration.lockRoi();
        calibration.setBackground(20, 20, 20);
        calibration.add(pair.get(0));
        calibration.add(pair.get(1));
        Assert.assertFalse(calibration.canEnable(limits));
        GatePose blocked = GateAngleEstimator.estimate(
                shared, 1_000L, 1_000L, calibration, null, 640, 480,
                calibration.roi(), calibration.masks(), limits);
        Assert.assertEquals(GatePose.Kind.UNCALIBRATED, blocked.kind);
        Assert.assertTrue(Double.isNaN(blocked.angleDeg));
    }

    @Test
    public void missingSectorOcclusionAndStaleFramesHaveNoAngle() {
        GateAngleCalibration thin = new GateAngleCalibration();
        thin.setFrame(640, 480);
        thin.lockRoi();
        thin.setBackground(20, 20, 20);
        thin.add(new GateAngleSample(20, view(GatePaint.RED, 0.50, -0.6)));
        thin.add(new GateAngleSample(80, view(GatePaint.RED, 0.25, 0.4)));
        Assert.assertFalse(thin.canEnable(limits));
        Assert.assertTrue(thin.problems(limits).get(0).contains("sector")
                || containsSector(thin.problems(limits)));

        GatePose occluded = GateAngleEstimator.estimate(
                new GateFeature(0, 0, 0, Double.NaN, Double.NaN, null, 0, 0, false, false),
                1_000L, 1_000L, covered(), null, 640, 480, GateRoi.starting(), masks, limits);
        Assert.assertEquals(GatePose.Kind.OCCLUDED, occluded.kind);

        GatePose stale = GateAngleEstimator.estimate(
                view(GatePaint.RED, 0.50, -0.6),
                1_000L,
                1_000L + GateEstimateLimits.DEFAULT_STALE_NANOS + 1L,
                covered(),
                null,
                640,
                480,
                GateRoi.starting(),
                masks,
                limits);
        Assert.assertEquals(GatePose.Kind.STALE, stale.kind);
        Assert.assertTrue(Double.isNaN(stale.angleDeg));

        GatePose missing = GateAngleEstimator.estimate(
                view(GatePaint.RED, 0.50, -0.6), 0L, 1_000L, covered(), null,
                640, 480, GateRoi.starting(), masks, limits);
        Assert.assertEquals(GatePose.Kind.MISSING, missing.kind);
    }

    @Test
    public void learnedOrderFollowsLabelsRatherThanAFixedPaintList() {
        GateAngleCalibration calibration = new GateAngleCalibration();
        calibration.setFrame(640, 480);
        calibration.lockRoi();
        calibration.setBackground(20, 20, 20);
        calibration.add(new GateAngleSample(10, view(GatePaint.BLACK, 0.40, -0.4)));
        calibration.add(new GateAngleSample(40, view(GatePaint.BLACK, 0.22, 0.4)));
        calibration.add(new GateAngleSample(130, view(GatePaint.RED, 0.45, -0.5)));
        calibration.add(new GateAngleSample(200, view(GatePaint.RED, 0.20, 0.5)));
        calibration.add(new GateAngleSample(250, view(GatePaint.BLUE, 0.48, -0.2)));
        calibration.add(new GateAngleSample(330, view(GatePaint.BLUE, 0.18, 0.6)));
        Assert.assertEquals(Arrays.asList(GatePaint.BLACK, GatePaint.RED, GatePaint.BLUE),
                calibration.learnedOrder());
        Assert.assertEquals(GatePaint.RED, calibration.nextPaint(GatePaint.BLACK));
        Assert.assertTrue(calibration.canEnable(limits));

        GatePose shifted = GateAngleEstimator.estimate(
                view(GatePaint.BLACK, 0.40, -0.4),
                5_000L,
                5_000L,
                calibration,
                null,
                640,
                480,
                new GateRoi(0.1, 0.1, 0.2, 0.2),
                calibration.masks(),
                limits);
        Assert.assertEquals(GatePose.Kind.INCOMPATIBLE, shifted.kind);
    }

    private static boolean containsSector(List<String> problems) {
        for (int i = 0; i < problems.size(); i++) {
            if (problems.get(i).contains("sector")) {
                return true;
            }
        }
        return false;
    }

    private GateAngleCalibration covered() {
        GateAngleCalibration calibration = new GateAngleCalibration();
        calibration.setFrame(640, 480);
        calibration.lockRoi();
        calibration.setBackground(20, 20, 20);
        calibration.setMasks(masks);
        calibration.add(new GateAngleSample(20, view(GatePaint.RED, 0.50, -0.6)));
        calibration.add(new GateAngleSample(80, view(GatePaint.RED, 0.25, 0.4)));
        calibration.add(new GateAngleSample(150, view(GatePaint.BLUE, 0.55, -0.5)));
        calibration.add(new GateAngleSample(200, view(GatePaint.BLUE, 0.22, 0.5)));
        calibration.add(new GateAngleSample(260, view(GatePaint.BLACK, 0.48, -0.3)));
        calibration.add(new GateAngleSample(320, view(GatePaint.BLACK, 0.20, 0.6)));
        Assert.assertTrue(calibration.canEnable(limits));
        return calibration;
    }

    private static GateFeature view(GatePaint paint, double area, double centroidX) {
        double red = paint == GatePaint.RED ? area : 0.0;
        double blue = paint == GatePaint.BLUE ? area : 0.0;
        double black = paint == GatePaint.BLACK ? area : 0.0;
        return new GateFeature(red, blue, black, centroidX, 0.0, paint, area, 0.8, false, false);
    }
}
