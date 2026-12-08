package org.firstinspires.ftc.teamcode.opmodes.auto.modular;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import java.util.Arrays;
import java.util.EnumMap;
import java.util.List;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Calculations;

public final class TwoTipRoutes {
    public static final double FIELD_SIZE_INCHES = 141.5;
    private static final double CHASSIS_HALF_LENGTH_INCHES = 8.0;
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final double GARDEN_LANE_X = 7;
    private static final double FORWARD_FAR_SHOT_HEADING_DEGREES = 65.0;
    private static final double FAR_SHOT_TO_GARDEN_TURN_END = 0.55;
    private static final double FAR_PARTNER_FLOWER_TURN_START = 0.35;
    public enum Stop {
        CLOSE_START(53.0036, CHASSIS_HALF_LENGTH_INCHES, 90),
        CLOSE_SHOT(29.23, 18.08, 90),

        FAR_START(30.257825, 132.73728, 270),
        FAR_PARTNER_START(16.50773966246547, FIELD_SIZE_INCHES - CHASSIS_HALF_LENGTH_INCHES, 270),
        GARDEN_PREP(GARDEN_LANE_X, 18.2961, 270),
        GARDEN(GARDEN_LANE_X, 8.0, 270),
        FAR_SHOT(29.23, 123.42, 270),
        FAR_FLOWER_PREP(46.75, 118.75, 90),
        FAR_FLOWER(45.2381, 129.15, 90),
        SIDE_FLOWER_PREP(23.4507, 47.1668, 180),
        SIDE_FLOWER(10.25, 48.0662, 180),
        CLOSE_PARK(12.71, 93.61, 0),
        FAR_PARK(12, 118.64, 0);
        public final Pose pose;
        Stop(double x, double y, double heading) { pose = POSES.of(x, y, heading); }
    }

    public static final class Leg {
        public final Stop from;
        public final Stop to;
        private final List<Pose> controls;
        private Leg(Stop from, Stop to, Pose... controls) {
            this.from = from;
            this.to = to;
            this.controls = Arrays.asList(controls);
        }
        public Path path(Pose actualStart, Alliance alliance) {
            Pose target = targetPose(alliance);
            if (controls.isEmpty()) return Paths.line(actualStart, target).linear(actualStart, target);
            Pose[] points = new Pose[controls.size() + 2];
            points[0] = actualStart;
            for (int i = 0; i < controls.size(); i++) {
                points[i + 1] = transformPose(controls.get(i), alliance);
            }
            points[points.length - 1] = target;
            Path curve = Paths.curve(points);
            if (from == Stop.FAR_SHOT && to == Stop.GARDEN_PREP) {
                // Finish the turn before passing Side Flower near the wall.
                return curve.linear(actualStart, target, FAR_SHOT_TO_GARDEN_TURN_END);
            }
            if (from == Stop.FAR_PARTNER_START && to == Stop.FAR_FLOWER_PREP) {
                // Leave the perimeter before the outside rear corner swings toward the wall.
                return curve.heading(Interpolator.piecewise()
                        .until(FAR_PARTNER_FLOWER_TURN_START, Interpolator.constant(actualStart))
                        .until(1.0, Interpolator.linear(actualStart, target)));
            }
            return curve.linear(actualStart, target);
        }

        private Pose targetPose(Alliance alliance) {
            Pose target = to.pose;
            if (to == Stop.FAR_SHOT && (from == Stop.CLOSE_SHOT || from == Stop.SIDE_FLOWER_PREP)) {
                target = POSES.of(target.x(), target.y(), FORWARD_FAR_SHOT_HEADING_DEGREES);
            }
            return transformPose(target, alliance);
        }

        private Leg reversed() {
            Pose[] reversed = new Pose[controls.size()];
            for (int i = 0; i < reversed.length; i++) reversed[i] = controls.get(reversed.length - 1 - i);
            return new Leg(to, from, reversed);
        }
    }

    private final EnumMap<Stop, EnumMap<Stop, List<Leg>>> routes = new EnumMap<>(Stop.class);
    public TwoTipRoutes() {
        pair(leg(Stop.GARDEN_PREP, Stop.GARDEN));
        register(leg(Stop.CLOSE_START, Stop.GARDEN_PREP, 46.5, 22),
                leg(Stop.GARDEN_PREP, Stop.GARDEN));
        register(leg(Stop.CLOSE_START, Stop.FAR_FLOWER_PREP, 50, 32, 75, 68, 60, 107),
                leg(Stop.FAR_FLOWER_PREP, Stop.FAR_FLOWER));
        register(leg(Stop.CLOSE_START, Stop.SIDE_FLOWER_PREP),
                leg(Stop.SIDE_FLOWER_PREP, Stop.SIDE_FLOWER));
        register(leg(Stop.CLOSE_START, Stop.FAR_SHOT, 15, 60));
        register(leg(Stop.CLOSE_START, Stop.FAR_PARK, 25.5, 40.5));
        register(leg(Stop.CLOSE_START, Stop.CLOSE_PARK, 26, 32));

        pair(leg(Stop.CLOSE_SHOT, Stop.GARDEN_PREP),
                leg(Stop.GARDEN_PREP, Stop.GARDEN));
        register(leg(Stop.FAR_SHOT, Stop.GARDEN_PREP, 26, 66),
                leg(Stop.GARDEN_PREP, Stop.GARDEN));
        register(leg(Stop.GARDEN, Stop.GARDEN_PREP), leg(Stop.GARDEN_PREP, Stop.FAR_SHOT));

        pair(leg(Stop.CLOSE_SHOT, Stop.FAR_FLOWER_PREP, 22.5, 102),
                leg(Stop.FAR_FLOWER_PREP, Stop.FAR_FLOWER));
        pair(leg(Stop.FAR_SHOT, Stop.FAR_FLOWER_PREP),
                leg(Stop.FAR_FLOWER_PREP, Stop.FAR_FLOWER));

        pair(leg(Stop.CLOSE_SHOT, Stop.SIDE_FLOWER_PREP),
                leg(Stop.SIDE_FLOWER_PREP, Stop.SIDE_FLOWER));
        pair(leg(Stop.FAR_SHOT, Stop.SIDE_FLOWER_PREP),
                leg(Stop.SIDE_FLOWER_PREP, Stop.SIDE_FLOWER));

        registerFarStartRoutes(Stop.FAR_START);
        registerFarStartRoutes(Stop.FAR_PARTNER_START);

        pair(leg(Stop.CLOSE_SHOT, Stop.FAR_SHOT));

        register(leg(Stop.CLOSE_SHOT, Stop.FAR_PARK));
        register(leg(Stop.FAR_SHOT, Stop.FAR_PARK));
        pair(leg(Stop.GARDEN, Stop.GARDEN_PREP),
                leg(Stop.GARDEN_PREP, Stop.FAR_PARK, 21, 46.5));
        register(leg(Stop.FAR_FLOWER, Stop.FAR_FLOWER_PREP),
                leg(Stop.FAR_FLOWER_PREP, Stop.FAR_PARK));
        pair(leg(Stop.SIDE_FLOWER, Stop.SIDE_FLOWER_PREP),
                leg(Stop.SIDE_FLOWER_PREP, Stop.FAR_PARK));

        register(leg(Stop.CLOSE_SHOT, Stop.CLOSE_PARK));
        register(leg(Stop.FAR_SHOT, Stop.CLOSE_PARK));
        register(leg(Stop.GARDEN, Stop.GARDEN_PREP), leg(Stop.GARDEN_PREP, Stop.CLOSE_PARK, 21, 46.5));
        register(leg(Stop.FAR_FLOWER, Stop.FAR_FLOWER_PREP),
                leg(Stop.FAR_FLOWER_PREP, Stop.CLOSE_PARK, 27, 96));
        register(leg(Stop.SIDE_FLOWER, Stop.SIDE_FLOWER_PREP),
                leg(Stop.SIDE_FLOWER_PREP, Stop.CLOSE_PARK, 27, 76));
    }

    private void registerFarStartRoutes(Stop start) {
        register(leg(start, Stop.GARDEN_PREP), leg(Stop.GARDEN_PREP, Stop.GARDEN));
        register(leg(start, Stop.FAR_FLOWER_PREP, 31.5, 130.5), leg(Stop.FAR_FLOWER_PREP, Stop.FAR_FLOWER));
        register(leg(start, Stop.SIDE_FLOWER_PREP), leg(Stop.SIDE_FLOWER_PREP, Stop.SIDE_FLOWER));
        register(leg(start, Stop.CLOSE_SHOT));
        register(leg(start, Stop.CLOSE_PARK));
        register(leg(start, Stop.FAR_PARK));
    }

    private static Leg leg(Stop from, Stop to, double... xy) {
        Pose[] controls = new Pose[xy.length / 2];
        for (int i = 0; i < controls.length; i++) controls[i] = POSES.of(xy[2*i], xy[2*i+1], 0);
        return new Leg(from, to, controls);
    }

    private void pair(Leg... forward) {
        register(forward);
        Leg[] reverse = new Leg[forward.length];
        for (int i = 0; i < reverse.length; i++) reverse[i] = forward[reverse.length - 1 - i].reversed();
        register(reverse);
    }

    private void register(Leg... legs) {
        routes.computeIfAbsent(legs[0].from, k -> new EnumMap<>(Stop.class))
                .put(legs[legs.length - 1].to, Arrays.asList(legs));
    }

    public List<Leg> between(Stop from, Stop to) {
        return routes.get(from).get(to);
    }

    public static Stop pickup(TwoTipPlan.Pickup pickup) {
        return pickup == TwoTipPlan.Pickup.GARDEN ? Stop.GARDEN
                : pickup == TwoTipPlan.Pickup.FAR_FLOWER ? Stop.FAR_FLOWER : Stop.SIDE_FLOWER;
    }

    public static Stop start(TwoTipPlan.Hive side) {
        return side == TwoTipPlan.Hive.CLOSE ? Stop.CLOSE_START : Stop.FAR_START;
    }

    public static Stop start(TwoTipPlan.Hive side, TwoTipPlan.Mode mode) {
        return side == TwoTipPlan.Hive.FAR && mode == TwoTipPlan.Mode.PARTNER_FAR
                ? Stop.FAR_PARTNER_START : start(side);
    }

    public static Stop shooting(TwoTipPlan.Hive hive) {
        return hive == TwoTipPlan.Hive.CLOSE ? Stop.CLOSE_SHOT : Stop.FAR_SHOT;
    }

    public static Stop park(TwoTipPlan.Hive side) {
        return side == TwoTipPlan.Hive.CLOSE ? Stop.CLOSE_PARK : Stop.FAR_PARK;
    }

    public static Pose transformPose(Pose pose, Alliance alliance) {
        if (alliance == Alliance.RED) return pose;
        double x = FIELD_SIZE_INCHES - pose.x();
        double y = FIELD_SIZE_INCHES - pose.y();
        double headingDegrees = Calculations.normalize(Math.toDegrees(pose.heading()) + 180.0);
        return POSES.of(x, y, headingDegrees);
    }

    public static Pose startPose(TwoTipPlan.Hive side, Alliance alliance) {
        return transformPose(start(side).pose, alliance);
    }
}
