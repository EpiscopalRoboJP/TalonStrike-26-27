package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * Optional upward-cell aim from the BIOBUZZ AprilTag clusters.
 * The default camera name is Webcam 1. That is also the ball and gate camera,
 * so a cycle that has turned on gate indexing must call {@link #openSeparate}
 * and use a second camera. One portal per camera. Tags are never a field pose.
 * A missing camera leaves the fixed shot pose in charge.
 */
public final class HiveCellAim implements FastFeeder.TipWatch {
    public enum Kind {
        UNAVAILABLE,
        NONE,
        TIPPING,
        UPWARD
    }

    public static final String CAMERA_NAME = "Webcam 1";
    public static final String SEPARATE_CAMERA_NAME = "Webcam 2";

    public static final class Sample {
        public final Kind kind;
        public final double bearingDeg;
        public final double rollDeg;
        public final String name;

        private Sample(Kind kind, double bearingDeg, double rollDeg, String name) {
            this.kind = kind;
            this.bearingDeg = bearingDeg;
            this.rollDeg = rollDeg;
            this.name = name;
        }

        public static Sample unavailable() {
            return new Sample(Kind.UNAVAILABLE, 0.0, 0.0, "");
        }
    }

    private final VisionPortal portal;
    private final AprilTagProcessor aprilTag;
    private final java.util.function.BooleanSupplier blueSide;
    private Sample last = Sample.unavailable();

    private HiveCellAim(VisionPortal portal, AprilTagProcessor aprilTag,
            java.util.function.BooleanSupplier blueSide) {
        this.portal = portal;
        this.aprilTag = aprilTag;
        this.blueSide = blueSide;
    }

    public static HiveCellAim openIfConfigured(HardwareMap hardwareMap,
            java.util.function.BooleanSupplier blueSide) {
        return openNamed(hardwareMap, blueSide, CAMERA_NAME);
    }

    /** Hive camera that is not the ball and gate webcam. */
    public static HiveCellAim openSeparate(HardwareMap hardwareMap,
            java.util.function.BooleanSupplier blueSide) {
        return openNamed(hardwareMap, blueSide, SEPARATE_CAMERA_NAME);
    }

    public static HiveCellAim openNamed(HardwareMap hardwareMap,
            java.util.function.BooleanSupplier blueSide, String cameraName) {
        if (cameraName == null || cameraName.length() == 0) {
            return null;
        }
        WebcamName webcam;
        try {
            webcam = hardwareMap.get(WebcamName.class, cameraName);
        } catch (RuntimeException exception) {
            return null;
        }
        AprilTagProcessor processor;
        VisionPortal vision;
        try {
            processor = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            vision = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .addProcessor(processor)
                    .build();
        } catch (RuntimeException exception) {
            return null;
        }
        return new HiveCellAim(vision, processor, blueSide);
    }

    public boolean available() {
        return portal != null;
    }

    public Sample sample() {
        if (aprilTag == null) {
            last = Sample.unavailable();
            return last;
        }
        List<AprilTagDetection> detections;
        try {
            detections = aprilTag.getDetections();
        } catch (RuntimeException exception) {
            last = Sample.unavailable();
            return last;
        }
        char alliance = blueSide.getAsBoolean() ? 'B' : 'R';
        Candidate upward = null;
        Candidate tipping = null;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.metadata.name == null || detection.ftcPose == null) {
                continue;
            }
            String name = cluster.metadata.name;
            if (name.isEmpty() || Character.toUpperCase(name.charAt(0)) != alliance) {
                continue;
            }
            if (cluster.percentClusterFound < BiobuzzMechanisms.MIN_CLUSTER_PERCENT) {
                continue;
            }
            double roll = detection.ftcPose.roll;
            double absRoll = Math.abs(roll);
            Candidate candidate = new Candidate(name, detection.ftcPose.bearing, roll, cluster.percentClusterFound);
            if (absRoll < BiobuzzMechanisms.TIP_ROLL_DEGREES) {
                upward = better(upward, candidate);
            } else if (absRoll < 90.0) {
                tipping = better(tipping, candidate);
            }
        }
        if (upward != null) {
            last = new Sample(Kind.UPWARD, upward.bearingDeg, upward.rollDeg, upward.name);
        } else if (tipping != null) {
            last = new Sample(Kind.TIPPING, tipping.bearingDeg, tipping.rollDeg, tipping.name);
        } else {
            last = new Sample(Kind.NONE, 0.0, 0.0, "");
        }
        return last;
    }

    /** Heading change, in degrees, to add to the fixed shot. Clamped. Never a field pose. */
    public double headingNudgeDeg(Sample sample) {
        if (sample == null || sample.kind != Kind.UPWARD) {
            return 0.0;
        }
        double nudge = BiobuzzMechanisms.AIM_BEARING_SIGN * sample.bearingDeg;
        double limit = Math.abs(BiobuzzMechanisms.MAX_AIM_CORRECTION_DEG);
        if (nudge > limit) {
            return limit;
        }
        if (nudge < -limit) {
            return -limit;
        }
        return nudge;
    }

    @Override
    public boolean tipInProgress() {
        return sample().kind == Kind.TIPPING;
    }

    public void close() {
        if (portal != null) {
            portal.close();
        }
    }

    private static Candidate better(Candidate current, Candidate next) {
        if (current == null) {
            return next;
        }
        if (next.percent != current.percent) {
            return next.percent > current.percent ? next : current;
        }
        return Math.abs(next.bearingDeg) < Math.abs(current.bearingDeg) ? next : current;
    }

    private static final class Candidate {
        private final String name;
        private final double bearingDeg;
        private final double rollDeg;
        private final int percent;

        private Candidate(String name, double bearingDeg, double rollDeg, int percent) {
            this.name = name;
            this.bearingDeg = bearingDeg;
            this.rollDeg = rollDeg;
            this.percent = percent;
        }
    }
}
