package org.firstinspires.ftc.teamcode.opmodes.auto.modular;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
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
    private static final int DEFAULT_GARDEN_WALL_STALL_MS = 50;
    private static final double DEFAULT_GARDEN_WALL_APPROACH_RANGE_IN = 6.0;
    private static final int DEFAULT_FLOWER_STALL_MS = 500;
    public static volatile double collectionDwellMs = 300;
    public static volatile double feedMs = 1750;
    public static volatile double tipObservationMs = 100;
    public static volatile int gardenWallStallMs = DEFAULT_GARDEN_WALL_STALL_MS;
    public static volatile double gardenWallApproachRangeInches = DEFAULT_GARDEN_WALL_APPROACH_RANGE_IN;
    public static volatile int flowerStallMs = DEFAULT_FLOWER_STALL_MS;
    private static final double STOP_AFTER_MS = 30_000;
    private static final double FAR_HANDOFF_WAIT_MS = 15_000;
    private static final double SHOT_READINESS_MS = 100;
    private static final double MIN_TIME_FOR_CYCLE_MS = 7_500;
    private static final double HIVE_CHECK_WINDOW_DEGREES = 60.0;
    private static final double GARDEN_DWELL_MS = 100;
    private static final double GARDEN_APPROACH_SPEED_IN_PER_SEC = 50;
    private static final double FLOWER_APPROACH_SPEED_IN_PER_SEC = 60;
    private static final double SIDE_FLOWER_BACKUP_INCHES = 3.0;
    private static final double SIDE_FLOWER_ADJUSTMENT_SPEED_IN_PER_SEC = 30.0;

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
                Arrays.asList(Pickup.GARDEN, Pickup.FAR_FLOWER, Pickup.SIDE_FLOWER)
        );

        prompter = new Prompter(telemetry, gamepad1, gamepad2);
        prompter.prompt("Start side", new OptionPrompt<>("Start side", Hive.CLOSE, Hive.FAR));
        prompter.prompt("Auto type", new OptionPrompt<>("Auto type", Mode.SOLO, Mode.PARTNER_CLOSE, Mode.PARTNER_FAR));
        prompter.prompt("Park side", new OptionPrompt<>("Park side", Hive.FAR, Hive.CLOSE));
        prompter.prompt("Pickups", new MultiOptionPrompt<>(
                "Optional pickups IN ORDER; DONE with none = shoot and park", false, true, 3,
                Pickup.GARDEN, Pickup.FAR_FLOWER, Pickup.SIDE_FLOWER));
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
                    else if (!aborted) status = "Finished; " + plan.summary();
                })
        ).schedule();
    }

    static Command skip() {
        return Commands.instant(() -> { });
    }

    private Command nextCycle() {
        if (aborted) return skip();
        if (pickupIndex >= pickups.size()) {
            parkReason = "No pickups remaining";
            return skip();
        }
        if (!hasTimeForCycle()) return skip();
        Hive next = plan.next(hive, mode);
        if (next == null) {
            parkReason = "Hive attempts complete";
            return skip();
        }
        Pickup pickup = pickups.get(pickupIndex++);
        hive = next;
        return sequential(
                collect(pickup),
                Commands.lazy(() -> aborted || !hasTimeForCycle() ? skip()
                        : sequential(
                                travelToShot(),
                                Commands.lazy(() -> aborted || elapsedMs() >= STOP_AFTER_MS
                                        ? skip() : shootAndCheck()),
                                Commands.lazy(this::nextCycle)))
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
        double dwellMs = garden ? GARDEN_DWELL_MS : pickupDwell;
        return Commands.lazy(() -> aborted ? skip() : sequential(
                Commands.instant(() -> {
                    status = "Collecting " + pickup + " (pass " + pass + ")";
                    robot.intake.restart();
                }),
                travel(TwoTipRoutes.pickup(pickup)),
                Commands.lazy(() -> aborted ? skip() : sequential(
                        pickup == Pickup.SIDE_FLOWER ? adjustAtSideFlower() : skip(),
                        Commands.instant(() -> {
                            if (garden) robot.drivetrain.stopImmediately();
                        }),
                        Commands.waitMs(dwellMs)))
        ));
    }

    private Command adjustAtSideFlower() {
        Pose pickupPose = follower.pose();
        double awayFromWall = alliance == Alliance.RED ? SIDE_FLOWER_BACKUP_INCHES : -SIDE_FLOWER_BACKUP_INCHES;
        Pose backupPose = new Pose(pickupPose.x() + awayFromWall, pickupPose.y(), pickupPose.heading());
        return sequential(
                sideFlowerAdjustment(pickupPose, backupPose, "Side Flower backup"),
                Commands.lazy(() -> robot.drivetrain.getLastPathResult() == PathResult.COMPLETED
                        ? sideFlowerAdjustment(follower.pose(), pickupPose, "Side Flower return")
                        : skip()));
    }

    private Command sideFlowerAdjustment(Pose from, Pose to, String name) {
        Path path = Paths.line(from, to).linear(from, to)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(SIDE_FLOWER_ADJUSTMENT_SPEED_IN_PER_SEC));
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

    private Command travelToShot() {
        Stop destination = TwoTipRoutes.shooting(hive);
        Pose plannedPose = TwoTipRoutes.transformPose(destination.pose, alliance);
        return sequential(Commands.instant(() -> setShotSpeed(plannedPose)), travel(destination));
    }

    private Command travel(Stop destination) {
        return Commands.lazy(() -> aborted ? skip()
                : sequential(routes.between(location, destination).stream()
                        .map(this::travelLeg)
                        .toArray(Command[]::new)));
    }

    private Command travelLeg(TwoTipRoutes.Leg leg) {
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
            } else if (leg.to == Stop.FAR_FLOWER || leg.to == Stop.SIDE_FLOWER) {
                path = path.with(Constants.foresightConfig.maxVelocityConstraint.at(FLOWER_APPROACH_SPEED_IN_PER_SEC));
                int stallMs = flowerStallMs;
                drive = robot.drivetrain.followPath(path, stallMs > 0 ? stallMs : DEFAULT_FLOWER_STALL_MS);
            } else {
                drive = robot.drivetrain.followPath(path);
            }
            return sequential(
                    followPath(drive, leg.to.toString()),
                    Commands.instant(() -> {
                        PathResult result = robot.drivetrain.getLastPathResult();
                        if (result != PathResult.COMPLETED && result != PathResult.TIMED_OUT) {
                            aborted = true;
                            status = "Stopped: " + leg.from + " -> " + leg.to + " (" + result + ")";
                            robot.stopImmediately();
                            return;
                        }
                        // Advance the route cursor. The next leg still builds from the measured pose.
                        location = leg.to;
                        if (result == PathResult.TIMED_OUT) {
                            lastPathTimeout = leg.from + " -> " + leg.to;
                            status = "Path timed out; continuing";
                        } else {
                            status = "Arrived at " + leg.to;
                        }
                    })
            );
        });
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
        double readinessMs = waitForFarHandoff ? FAR_HANDOFF_WAIT_MS : SHOT_READINESS_MS;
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
                Commands.waitMs(tipObservationDuration),
                Commands.instant(() -> {
                    boolean targetVisible = robot.turret.hasCurrentHiveTag();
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

    private double elapsedMs() { return (System.nanoTime() - startedNanos) / 1e6; }

    @Override
    public void periodic() {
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
        telemetry.addData("Hive attempts", plan == null ? "Not configured" : plan.summary());
        telemetry.addData("Last shot", lastShot);
        telemetry.addData("Tip result", lastTip);
        if (!parkReason.isEmpty()) telemetry.addData("Parking reason", parkReason);
        if (follower == null) telemetry.update();
        super.periodic();
    }

}
