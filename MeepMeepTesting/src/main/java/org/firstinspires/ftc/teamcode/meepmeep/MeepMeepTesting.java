package org.firstinspires.ftc.teamcode.meepmeep;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.noahbres.meepmeep.MeepMeep;
import com.noahbres.meepmeep.core.colorscheme.ColorScheme;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueDark;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeBlueLight;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedDark;
import com.noahbres.meepmeep.core.colorscheme.scheme.ColorSchemeRedLight;
import com.noahbres.meepmeep.roadrunner.DefaultBotBuilder;
import com.noahbres.meepmeep.roadrunner.entity.RoadRunnerBotEntity;
import com.noahbres.meepmeep.roadrunner.entity.TrajectoryActionStub;
import com.noahbres.meepmeep.roadrunner.entity.TurnActionStub;

import org.firstinspires.ftc.teamcode.AutoProfile;
import org.firstinspires.ftc.teamcode.CycleRoute;

import java.awt.Frame;
import java.awt.GraphicsConfiguration;
import java.awt.GraphicsEnvironment;
import java.awt.Image;
import java.awt.Insets;
import java.awt.Rectangle;
import java.awt.Toolkit;
import java.io.IOException;
import java.util.Arrays;
import java.util.List;

import javax.imageio.ImageIO;

/**
 * Desktop preview of the autonomous routes. Run with {@code gradlew :MeepMeepTesting:run}.
 * Which route is drawn is the single {@code ROUTE} enum value below.
 *
 * Drive profiles use the robot's default motion constraints. CYCLE_PREVIEW_FEED_SECONDS
 * is a drawn pause, not a measured feed. CYCLE_PARK_AIM matches the return park
 * on purpose: shooting uses the fixed pose.
 *
 * All route geometry is shared with the robot in CycleRoute.
 */
public final class MeepMeepTesting {
    /** Change this one line to switch which auto is drawn. */
    private enum Route {
        SIMPLE,
        FULL,
        DELAY,
        CLEARANCE,
        PARK_D1,
        PARK_C6,
        CYCLE,
        CYCLE_PARK_SHOT,
        CYCLE_PARK_GARDEN,
        CYCLE_PARK_RETURN,
        CYCLE_PARK_AIM,
        CYCLE_BLUE,
        CYCLE_FAMILY
    }

    /**
     * CYCLE_FAMILY draws the full red cycle, the two early parks, and the blue
     * counterpart together. Park-from-return is the same drive path as the full cycle,
     * so it is not a fifth line. Any other value draws that one route.
     */
    private static final Route ROUTE = Route.CYCLE;
    /** For individual CYCLE_PARK_* previews; CYCLE_FAMILY keeps its two red comparisons. */
    private static final boolean BLUE_EARLY_PARK_PREVIEW = false;
    private static final int MAX_FIELD_SIZE = 960;
    private static final int WINDOW_CHROME_AND_MARGIN = 64;
    private static final int PLAYBACK_ROW_HEIGHT = 20;

    private MeepMeepTesting() {
    }

    public static void main(String[] args) {
        System.setProperty("sun.java2d.opengl", "true");

        Rectangle workArea = screenWorkArea();
        // MeepMeep takes a fixed square canvas size, not the outer window size.
        // Each displayed route adds a playback row below the field.
        int playbackRows = ROUTE == Route.CYCLE_FAMILY ? 4 : 1;
        int fieldSize = Math.min(MAX_FIELD_SIZE, Math.min(
                workArea.width - WINDOW_CHROME_AND_MARGIN,
                workArea.height - WINDOW_CHROME_AND_MARGIN - playbackRows * PLAYBACK_ROW_HEIGHT));
        MeepMeep meepMeep = new MeepMeep(fieldSize);
        meepMeep.setBackground(loadBiobuzzField())
                .setBackgroundAlpha(1.0f);

        if (ROUTE == Route.CYCLE_FAMILY) {
            addRoute(meepMeep, Route.CYCLE, new ColorSchemeRedDark());
            addRoute(meepMeep, Route.CYCLE_PARK_GARDEN, new ColorSchemeRedLight());
            addRoute(meepMeep, Route.CYCLE_PARK_SHOT, new ColorSchemeBlueLight());
            addRoute(meepMeep, Route.CYCLE_BLUE, new ColorSchemeBlueDark());
        } else {
            addRoute(meepMeep, ROUTE, new ColorSchemeRedDark());
        }

        Frame window = meepMeep.getWindowFrame();
        window.setLocation(
                workArea.x + (workArea.width - window.getWidth()) / 2,
                workArea.y + (workArea.height - window.getHeight()) / 2);
        meepMeep.start();
    }

    private static Rectangle screenWorkArea() {
        GraphicsConfiguration screen = GraphicsEnvironment.getLocalGraphicsEnvironment()
                .getDefaultScreenDevice()
                .getDefaultConfiguration();
        Rectangle bounds = screen.getBounds();
        Insets insets = Toolkit.getDefaultToolkit().getScreenInsets(screen);
        return new Rectangle(
                bounds.x + insets.left,
                bounds.y + insets.top,
                bounds.width - insets.left - insets.right,
                bounds.height - insets.top - insets.bottom);
    }

    private static void addRoute(MeepMeep meepMeep, Route route, ColorScheme scheme) {
        Pose2d start = startPose(route);
        RoadRunnerBotEntity bot = new DefaultBotBuilder(meepMeep)
                .setDimensions(AutoProfile.ROBOT_IN, AutoProfile.ROBOT_IN)
                .setStartPose(start)
                .setColorScheme(scheme)
                .setConstraints(
                        AutoProfile.MAX_WHEEL_VEL,
                        AutoProfile.MAX_PROFILE_ACCEL,
                        AutoProfile.MAX_ANG_VEL,
                        AutoProfile.MAX_ANG_ACCEL,
                        AutoProfile.TRACK_WIDTH_IN)
                .build();
        Action action = buildRoute(route, start);
        if (action != null) {
            bot.runAction(action);
        }
        meepMeep.addEntity(bot);
    }

    /** Delay starts on the far wall. Blue Cycle uses the opposite side of the field layout. */
    private static Pose2d startPose(Route route) {
        return CycleRoute.start(mode(route), blueSide(route));
    }

    private static CycleRoute.Mode mode(Route route) {
        switch (route) {
            case FULL:
                return CycleRoute.Mode.FULL;
            case DELAY:
                return CycleRoute.Mode.DELAY;
            case SIMPLE:
            case CLEARANCE:
                return CycleRoute.Mode.SIMPLE;
            case PARK_D1:
            case PARK_C6:
                return CycleRoute.Mode.PARK;
            default:
                return CycleRoute.Mode.CYCLE;
        }
    }

    private static boolean isCycle(Route route) {
        return route == Route.CYCLE
                || route == Route.CYCLE_PARK_SHOT
                || route == Route.CYCLE_PARK_GARDEN
                || route == Route.CYCLE_PARK_RETURN
                || route == Route.CYCLE_PARK_AIM
                || route == Route.CYCLE_BLUE;
    }

    private static boolean blueSide(Route route) {
        return route == Route.CYCLE_BLUE || route == Route.PARK_D1
                || (ROUTE != Route.CYCLE_FAMILY && BLUE_EARLY_PARK_PREVIEW
                && route != Route.CYCLE && isCycle(route));
    }

    private static Action buildRoute(Route route, Pose2d start) {
        CycleRoute.Mode mode = mode(route);
        CycleRoute cycle = new CycleRoute(mode, blueSide(route), start);
        CyclePreview path = new CyclePreview(actionBuilder(start), start);
        if (mode == CycleRoute.Mode.DELAY) {
            path.builder = path.builder.waitSeconds(AutoProfile.DELAY_SECONDS);
        }
        if (mode != CycleRoute.Mode.PARK) {
            path.append(cycle.shot(start, cycle.firstShot()));
        }
        if (mode != CycleRoute.Mode.PARK && route != Route.CLEARANCE && route != Route.CYCLE_PARK_SHOT) {
            path.builder = path.builder.waitSeconds(AutoProfile.CYCLE_PREVIEW_FEED_SECONDS);
            List<CycleRoute.Pickup> pickups = cycle.pickups();
            for (int i = 0; i < pickups.size(); i++) {
                CycleRoute.Pickup pickup = pickups.get(i);
                path.append(cycle.lineup(path.pose, pickup));
                path.append(cycle.push(path.pose, pickup));
                if (route != Route.CYCLE_PARK_GARDEN || i != pickups.size() - 1) {
                    path.append(cycle.retract(path.pose));
                }
            }
            if (mode == CycleRoute.Mode.CYCLE && route != Route.CYCLE_PARK_GARDEN) {
                path.append(cycle.shot(path.pose, cycle.secondShot()));
                if (route == Route.CYCLE || route == Route.CYCLE_BLUE) {
                    path.builder = path.builder.waitSeconds(AutoProfile.CYCLE_PREVIEW_FEED_SECONDS);
                }
            }
        }
        path.append(cycle.park(path.pose));
        return path.builder.build();
    }

    private static TrajectoryActionBuilder actionBuilder(Pose2d start) {
        MecanumKinematics kinematics = new MecanumKinematics(AutoProfile.TRACK_WIDTH_IN,
                AutoProfile.DEFAULT_FORWARD_IN_PER_TICK / AutoProfile.DEFAULT_LATERAL_IN_PER_TICK);
        return new TrajectoryActionBuilder(TurnActionStub::new, TrajectoryActionStub::new,
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                start, 0.0,
                new TurnConstraints(AutoProfile.MAX_ANG_VEL, -AutoProfile.MAX_ANG_ACCEL, AutoProfile.MAX_ANG_ACCEL),
                new MinVelConstraint(Arrays.asList(
                        kinematics.new WheelVelConstraint(AutoProfile.MAX_WHEEL_VEL),
                        new AngularVelConstraint(AutoProfile.MAX_ANG_VEL))),
                new ProfileAccelConstraint(AutoProfile.MIN_PROFILE_ACCEL, AutoProfile.MAX_PROFILE_ACCEL));
    }

    private static final class CyclePreview {
        private TrajectoryActionBuilder builder;
        private Pose2d pose;

        private CyclePreview(TrajectoryActionBuilder builder, Pose2d pose) {
            this.builder = builder;
            this.pose = pose;
        }

        private void append(List<CycleRoute.Step> steps) {
            for (CycleRoute.Step step : steps) {
                builder = step.append(builder);
                pose = step.to;
            }
        }
    }

    private static Image loadBiobuzzField() {
        try {
            return ImageIO.read(MeepMeepTesting.class.getResource("/field-biobuzz.png"));
        } catch (IOException | IllegalArgumentException e) {
            throw new IllegalStateException("Missing BIOBUZZ field image field-biobuzz.png", e);
        }
    }
}
