package org.firstinspires.ftc.teamcode.vision;

/**
 * Measured paddle view inside one ROI. Areas are fractions of that ROI.
 * Centroid is signed: -1 is the left or top edge, +1 is the right or bottom.
 * Nothing here is an angle.
 */
public final class GateFeature {
    public final double redArea;
    public final double blueArea;
    public final double blackArea;
    public final double centroidX;
    public final double centroidY;
    public final GatePaint dominant;
    public final double coverage;
    public final double confidence;
    public final boolean clipped;
    public final boolean blend;

    public GateFeature(double redArea, double blueArea, double blackArea, double centroidX,
            double centroidY, GatePaint dominant, double coverage, double confidence,
            boolean clipped, boolean blend) {
        this.redArea = redArea;
        this.blueArea = blueArea;
        this.blackArea = blackArea;
        this.centroidX = centroidX;
        this.centroidY = centroidY;
        this.dominant = dominant;
        this.coverage = coverage;
        this.confidence = confidence;
        this.clipped = clipped;
        this.blend = blend;
    }

    public static double distance(GateFeature live, GateFeature saved, double centroidWeight) {
        double dr = live.redArea - saved.redArea;
        double db = live.blueArea - saved.blueArea;
        double dg = live.blackArea - saved.blackArea;
        double color = Math.sqrt(dr * dr + db * db + dg * dg);
        if (Double.isNaN(live.centroidX) || Double.isNaN(saved.centroidX)
                || Double.isNaN(live.centroidY) || Double.isNaN(saved.centroidY)) {
            return color + centroidWeight * 2.0;
        }
        double dx = live.centroidX - saved.centroidX;
        double dy = live.centroidY - saved.centroidY;
        return color + centroidWeight * Math.sqrt(dx * dx + dy * dy);
    }
}
