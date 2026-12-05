package org.firstinspires.ftc.teamcode.vision;

/** One driver-labeled view. The angle is the number the driver entered. */
public final class GateAngleSample {
    public final double angleDeg;
    public final GateFeature feature;

    public GateAngleSample(double angleDeg, GateFeature feature) {
        this.angleDeg = GatePose.wrap(angleDeg);
        this.feature = feature;
    }
}
