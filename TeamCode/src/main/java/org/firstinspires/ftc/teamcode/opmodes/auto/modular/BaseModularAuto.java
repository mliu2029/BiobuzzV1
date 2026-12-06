package org.firstinspires.ftc.teamcode.opmodes.auto.modular;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.skeletonarmy.marrow.prompts.MultiOptionPrompt;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Objects;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain.PathResult;
import org.firstinspires.ftc.teamcode.mechanisms.Limelight.HiveView;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.opmodes.auto.core.BaseAuto;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Hive;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Mode;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Pickup;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipRoutes.Stop;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Calculations;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.TurretConfig;

@Configurable
public abstract class BaseModularAuto extends BaseAuto {
    private static final int DEFAULT_GARDEN_WALL_STALL_MS = 100;
    private static final double DEFAULT_GARDEN_WALL_APPROACH_RANGE_IN = 6.0;
    private static final int DEFAULT_FLOWER_STALL_MS = 500;
    public static volatile double collectionDwellMs = 600;
    public static volatile double feedMs = 1750;
    public static volatile double tipObservationMs = 300;
    public static volatile int gardenWallStallMs = DEFAULT_GARDEN_WALL_STALL_MS;
    public static volatile double gardenWallApproachRangeInches = DEFAULT_GARDEN_WALL_APPROACH_RANGE_IN;
    public static volatile int flowerStallMs = DEFAULT_FLOWER_STALL_MS;
    private static final double STOP_AFTER_MS = 30_000;
    private static final double FAR_HANDOFF_WAIT_MS = 15_000;
    private static final double SHOT_READINESS_MS = 100;
    private static final double CLOSE_SOLO_SHOT_READINESS_MS = 350;
    private static final double CLOSE_SOLO_FAR_TAG_RECHECK_MS = 350;
    private static final double CLOSE_SOLO_FAR_TIP_EXTRA_MS = 150;
    private static final double MIN_TIME_FOR_CYCLE_MS = 7_500;
    private static final double FAR_PARK_SHOT_BUFFER_MS = 250;
    private static final double HIVE_CHECK_WINDOW_DEGREES = 60.0;
    private static final double GARDEN_DWELL_MS = 100;
    private static final double GARDEN_APPROACH_SPEED_IN_PER_SEC = 50;
    private static final double SIDE_FLOWER_ENTRY_SPEED_IN_PER_SEC = 50;
    private static final double FAR_FLOWER_ENTRY_SPEED_IN_PER_SEC = 50;
    private static final double FLOWER_STALL_RANGE_INCHES = 6;
    private static final double FLOWER_ADJUSTMENT_RANGE_INCHES = 3.0;
    private static final double FLOWER_BACKUP_INCHES = 3.0;
    private static final double FLOWER_RETURN_SETTLE_MS = 100;

    protected final Alliance alliance;
    private final Prompter prompter;
    private final TwoTipRoutes routes = new TwoTipRoutes();
    private List<Pickup> pickups;
    private TwoTipPlan plan;
    private Stop location;
    private Hive hive;
    private Hive startSide = Hive.CLOSE;
    private Hive parkSide = Hive.FAR;
    private Mode mode = Mode.SOLO;
    private long alignedSinceNanos;
    private boolean alignedWithVision;
    private boolean aborted;
    private boolean farHiveSeenDuringHandoff;
    private boolean closeSoloFinished;
    private boolean closeSoloFiredPreloadAtClose;
    private boolean closeSoloSawFarTag;
    private boolean closeSoloTriedCloseRecovery;
    private int pickupIndex;
    private double pickupDwell;
    private double feedDuration;
    private double tipObservationDuration;
    private long startedNanos;
    private String status = "Complete Marrow Prompter before START (or defaults will be used)";
    private String lastPathTimeout = "None";
    private String lastShot = "No shot yet";
    private String lastTip = "No shot yet";
    private String parkReason = "";

    protected BaseModularAuto(Robot robot, Alliance alliance) {
        super(robot);
        this.alliance = Objects.requireNonNull(alliance, "Alliance cannot be null");
        // Initialize Pinpoint during INIT so calibration can settle before START.
        robot.drivetrain.stopImmediately();

        applyPlanConfiguration(
                Hive.CLOSE,
                Hive.FAR,
                Mode.SOLO,
                Arrays.asList(Pickup.GARDEN, Pickup.SIDE_FLOWER, Pickup.FAR_FLOWER)
        );

        prompter = new Prompter(telemetry, gamepad1, gamepad2);
        prompter.prompt("Start side", new OptionPrompt<>("Start side", Hive.CLOSE, Hive.FAR));
        prompter.prompt("Auto type", new OptionPrompt<>("Auto type", Mode.SOLO, Mode.PARTNER_CLOSE, Mode.PARTNER_FAR));
        prompter.prompt("Park side", new OptionPrompt<>("Park side", Hive.FAR, Hive.CLOSE));
        prompter.prompt("Pickups", new MultiOptionPrompt<>(
                "Optional pickups IN ORDER; DONE with none = shoot and park", false, true, 3,
                Pickup.GARDEN, Pickup.SIDE_FLOWER, Pickup.FAR_FLOWER));
        prompter.showSummary().onComplete(() -> applyPlanConfiguration(
                prompter.get("Start side"),
                prompter.get("Park side"),
                prompter.get("Auto type"),
                prompter.getOrDefault("Pickups", Collections.emptyList())
        ));
    }

    private void applyPlanConfiguration(Hive startSide, Hive parkSide, Mode mode,
                                        List<Pickup> selectedPickups) {
        this.startSide = startSide;
        this.parkSide = parkSide;
        this.mode = mode;
        this.pickups = new ArrayList<>(selectedPickups);
        int farFlowerIndex = pickups.indexOf(Pickup.FAR_FLOWER);
        if (mode == Mode.PARTNER_FAR && farFlowerIndex >= 0) {
            pickups.add(farFlowerIndex + 1, Pickup.FAR_FLOWER);
        }
        this.plan = new TwoTipPlan();
        this.location = TwoTipRoutes.start(startSide);
        this.hive = mode.firstHive(startSide);
        this.status = "Configured: Start " + startSide + "; " + mode + "; park " + parkSide;
    }

    public HiveTarget getTargetHive(Hive hive) {
        if (alliance == Alliance.RED) {
            return hive == Hive.CLOSE ? HiveTarget.RED_CLOSE : HiveTarget.RED_FAR;
        } else {
            return hive == Hive.CLOSE ? HiveTarget.BLUE_FAR : HiveTarget.BLUE_CLOSE;
        }
    }

    @Override
    public void disabledPeriodic() {
        prompter.run();
        if (prompter.isCompleted()) {
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Auto", status);
            telemetry.addData("Pickups", pickups);
            Pose start = TwoTipRoutes.startPose(startSide, alliance);
            telemetry.addData("Start pose (in / deg)", "%.2f / %.2f / %.0f",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addLine("Feed 4 balls on every shooting cycle (timed).");
            telemetry.update();
        }
    }

    @Override
    public void start() {
        if (!prompter.isCompleted()) {
            status = "Warning: Prompter not confirmed; using defaults (" + status + ")";
        }
        pickupDwell = Math.max(0, Math.min(3000, Double.isFinite(collectionDwellMs) ? collectionDwellMs : 800));
        feedDuration = Math.max(0, Math.min(3000, Double.isFinite(feedMs) ? feedMs : 1000));
        tipObservationDuration = Math.max(0, Math.min(3000,
                Double.isFinite(tipObservationMs) ? tipObservationMs : 500));

        Pose startPose = TwoTipRoutes.startPose(startSide, alliance);
        if (!startAuto(alliance, startPose)) {
            status = "Stopped: Pinpoint start pose mismatch";
            return;
        }
        startedNanos = System.nanoTime();
        sequential(
                initAuto(),
                Commands.instant(this::aimAtHive),
                Commands.lazy(() -> hive == startSide
                        ? Commands.instant(() -> setShotSpeed(startPose))
                        : travelToShot()),
                Commands.lazy(() -> aborted ? skip() : shootAndCheck(startSide == Hive.FAR && hive == Hive.FAR)),
                Commands.lazy(this::nextCycle),
                Commands.lazy(this::park)
        ).raceWith(Commands.waitMs(STOP_AFTER_MS), Commands.waitUntil(this::hasPoseFault)).then(
                Commands.instant(() -> {
                    robot.stopImmediately();
                    if (hasPoseFault()) {
                        aborted = true;
                        status = "Stopped: invalid odometry pose";
                    } else if (elapsedMs() >= STOP_AFTER_MS) status = "Stopped at time limit";
                    else if (!aborted) status = "Finished; " + planSummary();
                })
        ).schedule();
    }

    static Command skip() {
        return Commands.instant(() -> { });
    }

    private Command nextCycle() {
        if (aborted || closeSoloFinished) return skip();
        if (pickupIndex >= pickups.size()) {
            parkReason = "No pickups remaining";
            return skip();
        }
        if (!hasTimeForCycle()) return skip();
        Hive next = isCloseSolo() ? Hive.FAR : plan.next(hive, mode);
        if (next == null) {
            parkReason = "Hive attempts complete";
            return skip();
        }
        Pickup pickup = pickups.get(pickupIndex++);
        hive = next;
        return sequential(collect(pickup), Commands.lazy(this::shootCollectedLoad));
    }

    private Command shootCollectedLoad() {
        if (aborted) return skip();
        boolean farParkShot = shouldShootFromFarPark();
        if (!farParkShot && !hasTimeForCycle()) return skip();
        return sequential(
                travelToShot(),
                Commands.lazy(() -> {
                    double remainingMs = STOP_AFTER_MS - elapsedMs();
                    if (aborted || remainingMs <= 0) return skip();
                    double shotMs = CLOSE_SOLO_SHOT_READINESS_MS + feedDuration + tipObservationForShot()
                            + FAR_PARK_SHOT_BUFFER_MS;
                    if (farParkShot && remainingMs < shotMs) {
                        parkReason = "Arrived at Far Park with too little time to finish the shot";
                        return skip();
                    }
                    return sequential(shootAndCheck(), Commands.lazy(this::nextCycle));
                })
        );
    }

    private boolean hasTimeForCycle() {
        if (elapsedMs() < STOP_AFTER_MS - MIN_TIME_FOR_CYCLE_MS) return true;
        parkReason = "Time budget low";
        return false;
    }

    private Command collect(Pickup pickup) {
        boolean garden = pickup == Pickup.GARDEN;
        return sequential(
                Commands.instant(() -> {
                    robot.ramp.setRaised(garden);
                    robot.transfer.setFeeding(false);
                    robot.turret.stopImmediately();
                }),
                garden
                        ? sequential(intakePass(pickup, 1), travel(Stop.GARDEN_PREP), intakePass(pickup, 2))
                        : intakePass(pickup, 1),
                Commands.lazy(() -> aborted ? skip() : Commands.instant(this::aimAtHive))
        );
    }

    private Command intakePass(Pickup pickup, int pass) {
        boolean garden = pickup == Pickup.GARDEN;
        double gardenDwell = isCloseSolo() && pass == 1 ? 0 : GARDEN_DWELL_MS;
        return Commands.lazy(() -> aborted ? skip() : sequential(
                Commands.instant(() -> {
                    status = "Collecting " + pickup + " (pass " + pass + ")";
                    robot.intake.restart();
                }),
                travel(TwoTipRoutes.pickup(pickup)),
                Commands.lazy(() -> {
                    if (aborted) return skip();
                    if (!garden) return finishFlowerIntake(pickup);
                    return sequential(Commands.instant(robot.drivetrain::stopImmediately),
                            gardenDwell > 0 ? Commands.waitMs(gardenDwell) : skip());
                })
        ));
    }

    private Command finishFlowerIntake(Pickup pickup) {
        Pose plannedPose = TwoTipRoutes.pickupPose(pickup, alliance);
        Pose pickupPose = follower.pose();
        if (pickupPose.distance(plannedPose) > FLOWER_ADJUSTMENT_RANGE_INCHES) return Commands.waitMs(pickupDwell);

        double heading = plannedPose.heading();
        Pose backupPose = new Pose(pickupPose.x() - FLOWER_BACKUP_INCHES * Math.cos(heading),
                pickupPose.y() - FLOWER_BACKUP_INCHES * Math.sin(heading), pickupPose.heading());
        double speed = flowerEntrySpeed(TwoTipRoutes.pickup(pickup));
        long startedAtPickup = System.nanoTime();
        return sequential(
                flowerAdjustment(pickupPose, backupPose, speed, pickup + " backup"),
                Commands.lazy(() -> robot.drivetrain.getLastPathResult() == PathResult.COMPLETED
                        ? flowerAdjustment(follower.pose(), pickupPose, speed, pickup + " return")
                        : skip()),
                Commands.lazy(() -> {
                    if (robot.drivetrain.getLastPathResult() != PathResult.COMPLETED) return Commands.waitMs(pickupDwell);
                    double spentMs = (System.nanoTime() - startedAtPickup) / 1e6;
                    double settleMs = Math.min(pickupDwell, FLOWER_RETURN_SETTLE_MS);
                    return Commands.waitMs(Math.max(settleMs, pickupDwell - spentMs));
                }));
    }

    private Command flowerAdjustment(Pose from, Pose to, double speed, String name) {
        Path path = Paths.line(from, to).linear(from, to)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(speed));
        return sequential(
                followPath(robot.drivetrain.followPath(path, DEFAULT_FLOWER_STALL_MS), name),
                Commands.instant(() -> {
                    if (robot.drivetrain.getLastPathResult() == PathResult.TIMED_OUT) lastPathTimeout = name;
                }));
    }

    private void aimAtHive() {
        robot.turret.useOdometryAim(follower::pose, getTargetHive(hive));
        robot.turret.setOdometryVisionEnabled(true);
        robot.limelight.setPipeline(TurretConfig.pipeline);
    }

    private boolean isCloseSolo() {
        return mode == Mode.SOLO && startSide == Hive.CLOSE;
    }

    private boolean shouldShootFromFarPark() {
        return isCloseSolo() && parkSide == Hive.FAR && hive == Hive.FAR && location == Stop.FAR_FLOWER;
    }

    private Command travelToShot() {
        boolean shootFromFarPark = shouldShootFromFarPark();
        Stop destination = shootFromFarPark ? Stop.FAR_PARK : TwoTipRoutes.shooting(hive);
        Pose plannedPose = TwoTipRoutes.transformPose(destination.pose, alliance);
        return sequential(Commands.instant(() -> setShotSpeed(plannedPose)), travel(destination, shootFromFarPark));
    }

    private Command travel(Stop destination) {
        return travel(destination, false);
    }

    private Command travel(Stop destination, boolean requireArrival) {
        return Commands.lazy(() -> {
            if (aborted || location == destination) return skip();
            List<TwoTipRoutes.Leg> legs = routes.between(location, destination);
            if ((destination == Stop.FAR_FLOWER || destination == Stop.SIDE_FLOWER) && legs.size() == 2) {
                return travelIntoFlower(legs.get(0), legs.get(1));
            }
            return sequential(legs.stream()
                    .map(leg -> travelLeg(leg, !requireArrival || leg.to != destination))
                    .toArray(Command[]::new));
        });
    }

    private static double flowerEntrySpeed(Stop flower) {
        return flower == Stop.FAR_FLOWER ? FAR_FLOWER_ENTRY_SPEED_IN_PER_SEC : SIDE_FLOWER_ENTRY_SPEED_IN_PER_SEC;
    }

    private Command travelIntoFlower(TwoTipRoutes.Leg approach, TwoTipRoutes.Leg pickup) {
        ForesightConfig config = Constants.foresightConfig;
        double entrySpeed = flowerEntrySpeed(pickup.to);
        Path lineup = approach.path(follower.pose(), alliance).with(
                config.pathSkip.at(false), config.parametricTConstraint.at(0.01));
        if (pickup.to == Stop.FAR_FLOWER && (approach.from == Stop.FAR_START || approach.from == Stop.FAR_SHOT)) {
            // These approaches turn sharply at the lineup point, so enter it at pickup speed.
            lineup = lineup.with(config.maxVelocityConstraint.at(entrySpeed));
        }
        Pose target = pickup.targetPose(alliance);
        Path entry = pickup.path(approach.targetPose(alliance), alliance)
                .with(config.maxVelocityConstraint.at(entrySpeed));
        int stallMs = flowerStallMs;
        Command drive = robot.drivetrain.followPath(Paths.path(lineup, entry),
                stallMs > 0 ? stallMs : DEFAULT_FLOWER_STALL_MS, FLOWER_STALL_RANGE_INCHES);
        return sequential(
                followPath(drive, pickup.to.toString()),
                Commands.instant(() -> finishTravel(approach.from, pickup.to,
                        follower.pose().distance(target) <= FLOWER_STALL_RANGE_INCHES)));
    }

    private Command travelLeg(TwoTipRoutes.Leg leg, boolean continueOnTimeout) {
        return Commands.lazy(() -> {
            if (aborted) return skip();
            Path path = leg.path(follower.pose(), alliance);
            Command drive;
            if (leg.to == Stop.GARDEN) {
                path = path.with(Constants.foresightConfig.maxVelocityConstraint.at(GARDEN_APPROACH_SPEED_IN_PER_SEC));
                int stallMs = gardenWallStallMs;
                double range = gardenWallApproachRangeInches;
                drive = robot.drivetrain.followPath(path,
                        stallMs > 0 ? stallMs : DEFAULT_GARDEN_WALL_STALL_MS,
                        Double.isFinite(range) && range > 0 ? range : DEFAULT_GARDEN_WALL_APPROACH_RANGE_IN);
            } else {
                drive = robot.drivetrain.followPath(path);
            }
            return sequential(
                    followPath(drive, leg.to.toString()),
                    Commands.instant(() -> finishTravel(leg.from, leg.to, continueOnTimeout))
            );
        });
    }

    private void finishTravel(Stop from, Stop to, boolean continueOnTimeout) {
        PathResult result = robot.drivetrain.getLastPathResult();
        if (result == PathResult.TIMED_OUT) lastPathTimeout = from + " -> " + to;
        if (result != PathResult.COMPLETED && !(result == PathResult.TIMED_OUT && continueOnTimeout)) {
            aborted = true;
            status = "Stopped: " + from + " -> " + to + " (" + result + ")";
            robot.stopImmediately();
            return;
        }
        // The departure still builds its path from the measured pose.
        location = to;
        status = result == PathResult.TIMED_OUT ? "Path timed out; continuing" : "Arrived at " + to;
    }

    private Command park() {
        if (aborted) return skip();
        status = "Parking (" + parkSide + ")";
        return sequential(
                Commands.instant(() -> {
                    robot.transfer.setFeeding(false);
                    robot.turret.stopImmediately();
                }),
                travel(TwoTipRoutes.park(parkSide))
        );
    }

    private Command shootAndCheck() {
        return shootAndCheck(false);
    }

    private Command shootAndCheck(boolean waitForFarHandoff) {
        double readinessMs = isCloseSolo() ? CLOSE_SOLO_SHOT_READINESS_MS
                : waitForFarHandoff ? FAR_HANDOFF_WAIT_MS : SHOT_READINESS_MS;
        return sequential(
                Commands.instant(() -> {
                    status = waitForFarHandoff ? "Waiting for far hive handoff" : "Aiming at " + hive;
                    farHiveSeenDuringHandoff = false;
                    robot.drivetrain.stopImmediately();
                    alignedSinceNanos = 0;
                    setShotSpeed(follower.pose());
                }),
                Commands.waitUntil(() -> {
                    HiveView view = alignedHiveView();
                    if (waitForFarHandoff) {
                        farHiveSeenDuringHandoff |= view == HiveView.VISIBLE;
                    }
                    return view == HiveView.VISIBLE && robot.shooter.isReady();
                }).raceWith(Commands.waitMs(readinessMs)),
                Commands.lazy(() -> {
                    if (isCloseSolo()) return checkCloseSoloShot();
                    HiveView view = alignedHiveView();
                    if (mode == Mode.SOLO && robot.turret.isWithinOdometryAim(HIVE_CHECK_WINDOW_DEGREES)
                            && !robot.turret.hasCurrentHiveTag()) {
                        return switchHiveWithCurrentLoad();
                    }
                    if (waitForFarHandoff && !farHiveSeenDuringHandoff && view != HiveView.VISIBLE) {
                        return shootCloseAfterHandoffTimeout();
                    }
                    return shoot(view);
                })
        );
    }

    private Command checkCloseSoloShot() {
        if (hasCloseSoloTargetTag()) return shoot(alignedHiveView());
        if (hive != Hive.FAR || !canRecoverCloseSoloPreload()) return handleCloseSoloMissingTag();

        return sequential(
                Commands.instant(() -> status = "Rechecking Far tag before Close recovery"),
                Commands.waitUntil(() -> alignedHiveView() == HiveView.VISIBLE && robot.shooter.isReady())
                        .raceWith(Commands.waitMs(CLOSE_SOLO_FAR_TAG_RECHECK_MS)),
                Commands.lazy(() -> hasCloseSoloTargetTag() ? shoot(alignedHiveView()) : handleCloseSoloMissingTag())
        );
    }

    private Command handleCloseSoloMissingTag() {
        lastTip = hive + ": no current target tag; held feed";
        if (hive == Hive.CLOSE && !closeSoloTriedCloseRecovery && hasTimeForCycle()) {
            hive = Hive.FAR;
            return travelWithCurrentLoad();
        }
        if (hive == Hive.FAR && canRecoverCloseSoloPreload() && hasTimeForCycle()) {
            closeSoloTriedCloseRecovery = true;
            hive = Hive.CLOSE;
            lastTip = "Far tag never seen; taking the Garden load back to Close";
            return travelWithCurrentLoad();
        }
        closeSoloFinished = true;
        parkReason = "No usable " + hive + " shot; parking with the load";
        return skip();
    }

    private boolean canRecoverCloseSoloPreload() {
        return closeSoloFiredPreloadAtClose && !closeSoloSawFarTag && !closeSoloTriedCloseRecovery
                && location == Stop.FAR_SHOT && pickupIndex == 1 && pickups.get(0) == Pickup.GARDEN;
    }

    private boolean hasCloseSoloTargetTag() {
        boolean visible = robot.turret.getTarget() == getTargetHive(hive) && robot.turret.hasCurrentHiveTag();
        if (visible && hive == Hive.FAR) closeSoloSawFarTag = true;
        return visible;
    }

    private Command switchHiveWithCurrentLoad() {
        plan.markTipped(hive);
        lastTip = hive + ": skipped (within 60 deg, no target tag)";
        Hive next = plan.next(hive, mode);
        if (next == null || !hasTimeForCycle()) return skip();
        hive = next;
        return travelWithCurrentLoad();
    }

    private Command shootCloseAfterHandoffTimeout() {
        hive = Hive.CLOSE;
        if (mode == Mode.PARTNER_FAR) mode = Mode.PARTNER_CLOSE;
        lastTip = "Far hive not seen in 15 s; taking preload to close hive";
        return travelWithCurrentLoad();
    }

    private Command travelWithCurrentLoad() {
        return sequential(
                Commands.instant(this::aimAtHive),
                travelToShot(),
                Commands.lazy(() -> aborted ? skip() : shootAndCheck())
        );
    }

    private void setShotSpeed(Pose pose) {
        HiveTarget target = getTargetHive(hive);
        double distance = Math.hypot(target.x - pose.x(), target.y - pose.y());
        double rpm = Double.isFinite(distance) && distance > 10
                ? Calculations.teleOpFlywheelRPM(distance) : Shooter.defaultRPM;
        robot.shooter.setVelocity(rpm);
    }

    private HiveView alignedHiveView() {
        if (alignedSinceNanos == 0 || alignedWithVision != (robot.turret.getVisionTagId() >= 0)) {
            return HiveView.UNKNOWN;
        }
        double alignedForMs = (System.nanoTime() - alignedSinceNanos) / 1e6;
        return robot.turret.getAlignedHiveView(alignedForMs);
    }

    private Command shoot(HiveView viewBeforeFeed) {
        return sequential(
                Commands.instant(() -> {
                    status = "Shooting " + hive + "; 4 balls (timed)";
                    lastShot = String.format("%s: %s, aim %s, flywheel %.0f / %.0f RPM",
                            hive, viewBeforeFeed, robot.turret.isAligned() ? "aligned" : "pending",
                            robot.shooter.getFlywheelVelocity(), robot.shooter.getTargetVelocity());
                    robot.transfer.setFeeding(true);
                    robot.intake.restart();
                }),
                Commands.waitMs(feedDuration),
                Commands.instant(() -> {
                    robot.transfer.setFeeding(false);
                    status = "Checking " + hive + " after shot";
                }),
                Commands.waitMs(tipObservationForShot()),
                Commands.instant(() -> {
                    boolean targetVisible = robot.turret.hasCurrentHiveTag();
                    if (isCloseSolo()) {
                        recordCloseSoloShot(targetVisible, alignedHiveView());
                        return;
                    }
                    boolean likelyTipped = robot.turret.isWithinOdometryAim(HIVE_CHECK_WINDOW_DEGREES)
                            && !targetVisible;
                    plan.record(hive, likelyTipped);
                    if (targetVisible) {
                        lastTip = hive + ": visible";
                    } else if (likelyTipped) {
                        lastTip = hive + ": assumed tipped (within 60 deg, no target tag)";
                    } else {
                        lastTip = hive + ": unconfirmed (outside odometry check window)";
                    }
                })
        );
    }

    private double tipObservationForShot() {
        return isCloseSolo() && hive == Hive.FAR
                ? Math.min(3000, tipObservationDuration + CLOSE_SOLO_FAR_TIP_EXTRA_MS)
                : tipObservationDuration;
    }

    private void recordCloseSoloShot(boolean targetVisible, HiveView view) {
        boolean alignedTagLoss = !targetVisible && view == HiveView.NO_TAGS;
        plan.record(hive, alignedTagLoss);
        if (hive == Hive.CLOSE) {
            closeSoloFiredPreloadAtClose |= pickupIndex == 0;
            lastTip = pickupIndex == 0 ? "Close preload fired; taking the next load to Far"
                    : "Close recovery shot fired; taking the next load to Far";
        } else if (alignedTagLoss) {
            closeSoloFinished = true;
            lastTip = "Far: aligned tag loss; likely tipped";
            parkReason = "Far side likely tipped";
        } else if (targetVisible) {
            lastTip = "Far: tag still visible; staying on this side";
        } else {
            lastTip = "Far: unconfirmed; rechecking with the next load";
        }
    }

    private double elapsedMs() { return (System.nanoTime() - startedNanos) / 1e6; }

    private String planSummary() {
        return isCloseSolo() ? plan.shotCounts() : plan.summary();
    }

    @Override
    public void periodic() {
        if (follower != null && isCloseSolo() && hive == Hive.FAR && !closeSoloSawFarTag) {
            hasCloseSoloTargetTag();
        }
        if (follower != null && robot.turret.isAligned()) {
            boolean usingVision = robot.turret.getVisionTagId() >= 0;
            if (alignedSinceNanos == 0 || alignedWithVision != usingVision) {
                alignedSinceNanos = System.nanoTime();
                alignedWithVision = usingVision;
            }
        } else {
            alignedSinceNanos = 0;
        }
        telemetry.addData("Modular auto", status);
        telemetry.addData("Last path timeout", lastPathTimeout);
        telemetry.addData("Hive attempts", plan == null ? "Not configured" : planSummary());
        telemetry.addData("Last shot", lastShot);
        telemetry.addData("Tip result", lastTip);
        if (!parkReason.isEmpty()) telemetry.addData("Parking reason", parkReason);
        if (follower == null) telemetry.update();
        super.periodic();
    }

}
