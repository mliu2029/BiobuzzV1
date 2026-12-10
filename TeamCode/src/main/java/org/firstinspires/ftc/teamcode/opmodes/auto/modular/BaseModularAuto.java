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
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.opmodes.auto.core.BaseAuto;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Hive;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Mode;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Pickup;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipRoutes.Stop;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.HiveTarget;

// Shoot the preload, then for each selected pickup: collect, drive to the shot, shoot, and check
// whether the hive tipped (its tag disappeared). Park when out of pickups, hives, or time.
@Configurable
public abstract class BaseModularAuto extends BaseAuto {
    private static final String AUTO_TYPE_PROMPT = "Auto type";
    private static final String OPENING_PROMPT = "Opening";
    private static final String PARK_ONLY = "Park only";
    public static double collectionDwellMs = 600;
    public static double feedMs = 2000;
    public static double tipObservationMs = 300;
    public static int gardenWallStallMs = 100;
    public static double gardenWallApproachRangeInches = 6.0;
    public static int flowerStallMs = 500;
    private static final double STOP_AFTER_MS = 30_000;
    private static final double MIN_TIME_FOR_CYCLE_MS = 7_000;
    private static final double SHOT_READY_TIMEOUT_MS = 100;
    private static final double CLOSE_SOLO_SHOT_READY_TIMEOUT_MS = 350;
    private static final double CLOSE_SOLO_FAR_TAG_RECHECK_MS = 350;
    private static final double CLOSE_SOLO_FAR_TIP_EXTRA_MS = 150;
    private static final double FAR_HANDOFF_WAIT_MS = 15_000;
    private static final double FAR_PARK_SHOT_BUFFER_MS = 250;
    // A missing tag only counts when odometry says the turret points within this of the hive.
    private static final double HIVE_CHECK_WINDOW_DEGREES = 60.0;
    private static final double FLOWER_ADJUSTMENT_RANGE_INCHES = 3.0;
    private static final double FLOWER_BACKUP_INCHES = 3.0;
    private static final double FLOWER_RETURN_SETTLE_MS = 100;
    private static final double GARDEN_DWELL_MS = 100;
    private static final double PICKUP_SPEED_IN_PER_SEC = 50;
    private static final double FLOWER_STALL_RANGE_INCHES = 6;

    protected final Alliance alliance;
    private final Prompter prompter;
    private final TwoTipRoutes routes = new TwoTipRoutes();
    private final TwoTipPlan plan = new TwoTipPlan();
    private List<Pickup> pickups;
    private Stop location;
    private Hive hive;
    private Hive startSide;
    private Hive parkSide;
    private Mode mode;
    private boolean parkOnly;
    private int pickupIndex;
    private long startedNanos;
    private String status = "";
    // Close Start Solo state.
    private boolean closeSoloFinished;
    private boolean closeSoloFiredPreloadAtClose;
    private boolean closeSoloSawFarTag;
    private boolean closeSoloTriedCloseRecovery;

    protected BaseModularAuto(Robot robot, Alliance alliance) {
        super(robot);
        this.alliance = alliance;
        robot.drivetrain.stopImmediately();

        applyPlanConfiguration(Hive.CLOSE, Hive.FAR, Mode.SOLO, false,
                Arrays.asList(Pickup.GARDEN, Pickup.SIDE_FLOWER, Pickup.FAR_FLOWER));

        prompter = new Prompter(telemetry, gamepad1, gamepad2);
        prompter.prompt("Start side", new OptionPrompt<>("Start side", Hive.CLOSE, Hive.FAR));
        prompter.prompt(AUTO_TYPE_PROMPT,
                new OptionPrompt<>(AUTO_TYPE_PROMPT, Mode.SOLO, Mode.PARTNER_CLOSE, Mode.PARTNER_FAR));
        prompter.prompt(OPENING_PROMPT, new OptionPrompt<>(OPENING_PROMPT, "Shoot", PARK_ONLY))
                .showIf(AUTO_TYPE_PROMPT, Mode.PARTNER_FAR);
        prompter.prompt("Park side", new OptionPrompt<>("Park side", Hive.FAR, Hive.CLOSE));
        prompter.prompt("Pickups", new MultiOptionPrompt<>(
                "Optional pickups IN ORDER; DONE with none = shoot and park", false, true, 3,
                Pickup.GARDEN, Pickup.SIDE_FLOWER, Pickup.FAR_FLOWER))
                .showIf(() -> !parkOnlySelected());
        prompter.showSummary().onComplete(() -> applyPlanConfiguration(
                prompter.get("Start side"),
                prompter.get("Park side"),
                prompter.get(AUTO_TYPE_PROMPT),
                parkOnlySelected(),
                prompter.getOrDefault("Pickups", Collections.emptyList())));
    }

    private boolean parkOnlySelected() {
        return prompter.get(AUTO_TYPE_PROMPT) == Mode.PARTNER_FAR
                && PARK_ONLY.equals(prompter.getOrDefault(OPENING_PROMPT, ""));
    }

    private void applyPlanConfiguration(Hive startSide, Hive parkSide, Mode mode,
                                        boolean parkOnly, List<Pickup> selectedPickups) {
        this.startSide = startSide;
        this.parkSide = parkSide;
        this.mode = mode;
        this.parkOnly = parkOnly;
        this.pickups = new ArrayList<>(selectedPickups);
        // Far partner visits the far flower twice.
        int farFlowerIndex = pickups.indexOf(Pickup.FAR_FLOWER);
        if (mode == Mode.PARTNER_FAR && farFlowerIndex >= 0) pickups.add(farFlowerIndex + 1, Pickup.FAR_FLOWER);
        this.location = TwoTipRoutes.start(startSide, mode);
        this.hive = mode.firstHive(startSide);
        this.status = "Start " + startSide + "; " + (parkOnly ? PARK_ONLY : mode) + "; park " + parkSide;
    }

    // Blue routes are the red routes rotated 180 degrees, so blue's route-close hive is BLUE_FAR.
    private HiveTarget targetHive() {
        if (alliance == Alliance.RED) return hive == Hive.CLOSE ? HiveTarget.RED_CLOSE : HiveTarget.RED_FAR;
        return hive == Hive.CLOSE ? HiveTarget.BLUE_FAR : HiveTarget.BLUE_CLOSE;
    }

    @Override
    public void disabledPeriodic() {
        prompter.run();
        if (!prompter.isCompleted()) return;
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Auto", status);
        if (!parkOnly) telemetry.addData("Pickups", pickups);
        telemetry.update();
    }

    @Override
    public void start() {
        startAuto(alliance, TwoTipRoutes.transformPose(location.pose, alliance));
        startedNanos = System.nanoTime();
        boolean farHandoff = startSide == Hive.FAR && hive == Hive.FAR;
        Command run = parkOnly ? park() : sequential(
                initAuto(),
                Commands.lazy(() -> hive == startSide ? Command.NOOP : travelToShot()),
                Commands.lazy(() -> shoot(farHandoff)),
                park());
        run.raceWith(Commands.waitMs(STOP_AFTER_MS))
                .then(Commands.instant(() -> {
                    robot.stopImmediately();
                    status = "Finished; " + plan.summary();
                }))
                .schedule();
    }

    private Command shoot(boolean farHandoff) {
        double readyTimeoutMs = isCloseSolo() ? CLOSE_SOLO_SHOT_READY_TIMEOUT_MS
                : farHandoff ? FAR_HANDOFF_WAIT_MS : SHOT_READY_TIMEOUT_MS;
        return sequential(
                Commands.instant(() -> {
                    status = "Aiming at " + hive;
                    robot.drivetrain.stopImmediately();
                    aimAt(targetHive(), follower.pose());
                }),
                Commands.waitUntil(() -> robot.turret.isAligned() && robot.turret.hasCurrentHiveTag()
                        && robot.shooter.isReady()).raceWith(Commands.waitMs(readyTimeoutMs)),
                Commands.lazy(() -> {
                    if (isCloseSolo()) return checkCloseSoloShot();
                    boolean visible = robot.turret.hasCurrentHiveTag();
                    // Far opening: the far tags never showed, so take the preload to the close hive.
                    if (farHandoff && !visible) return handOffToClose();
                    if (mode == Mode.SOLO && !visible && aimedAtHive()) return switchHive();
                    // Otherwise feed even if the tag, aim, or flywheel is still pending.
                    return feed();
                }));
    }

    private boolean aimedAtHive() {
        return robot.turret.isWithinOdometryAim(HIVE_CHECK_WINDOW_DEGREES);
    }

    private Command feed() {
        return sequential(
                Commands.instant(() -> {
                    status = "Shooting " + hive;
                    robot.transfer.setFeeding(true);
                    robot.intake.restart();
                }),
                Commands.waitMs(feedMs),
                Commands.instant(() -> robot.transfer.setFeeding(false)),
                Commands.waitMs(tipObservationForShot()),
                Commands.instant(() -> {
                    boolean visible = robot.turret.hasCurrentHiveTag();
                    boolean tipped = !visible && aimedAtHive();
                    plan.record(hive, tipped);
                    if (isCloseSolo()) recordCloseSoloShot(visible, tipped);
                }),
                Commands.lazy(this::nextCycle));
    }

    private double tipObservationForShot() {
        return isCloseSolo() && hive == Hive.FAR ? tipObservationMs + CLOSE_SOLO_FAR_TIP_EXTRA_MS : tipObservationMs;
    }

    // Solo, no tag while aimed at the hive: treat it as down and take this load to the other one.
    private Command switchHive() {
        plan.markTipped(hive);
        Hive next = plan.next(hive, mode);
        if (next == null || !hasTimeForCycle()) return Command.NOOP;
        hive = next;
        return carryLoadToShot();
    }

    private Command handOffToClose() {
        hive = Hive.CLOSE;
        if (mode == Mode.PARTNER_FAR) mode = Mode.PARTNER_CLOSE;
        return carryLoadToShot();
    }

    private Command carryLoadToShot() {
        return sequential(travelToShot(), Commands.lazy(() -> shoot(false)));
    }

    // ---- Close Start Solo: preload at Close, then every load goes to Far until Far tips. ----

    private boolean isCloseSolo() {
        return mode == Mode.SOLO && startSide == Hive.CLOSE;
    }

    // Close Solo only feeds with the target tag in view.
    private Command checkCloseSoloShot() {
        if (closeSoloSeesTarget()) return feed();
        if (hive != Hive.FAR || !canRecoverCloseSoloPreload()) return closeSoloMissingTag();
        // Give the Far tag one more chance before carrying the load back to Close.
        return sequential(
                Commands.waitUntil(() -> robot.turret.isAligned() && closeSoloSeesTarget() && robot.shooter.isReady())
                        .raceWith(Commands.waitMs(CLOSE_SOLO_FAR_TAG_RECHECK_MS)),
                Commands.lazy(() -> closeSoloSeesTarget() ? feed() : closeSoloMissingTag()));
    }

    private Command closeSoloMissingTag() {
        if (hive == Hive.CLOSE && !closeSoloTriedCloseRecovery && hasTimeForCycle()) {
            hive = Hive.FAR;
            return carryLoadToShot();
        }
        // The Close preload fired but Far was never seen: carry the Garden load back to Close once.
        if (hive == Hive.FAR && canRecoverCloseSoloPreload() && hasTimeForCycle()) {
            closeSoloTriedCloseRecovery = true;
            hive = Hive.CLOSE;
            return carryLoadToShot();
        }
        closeSoloFinished = true;
        return Command.NOOP;
    }

    private boolean canRecoverCloseSoloPreload() {
        return closeSoloFiredPreloadAtClose && !closeSoloSawFarTag && !closeSoloTriedCloseRecovery
                && location == Stop.FAR_SHOT && pickupIndex == 1 && pickups.get(0) == Pickup.GARDEN;
    }

    private boolean closeSoloSeesTarget() {
        boolean visible = robot.turret.getTarget() == targetHive() && robot.turret.hasCurrentHiveTag();
        if (visible && hive == Hive.FAR) closeSoloSawFarTag = true;
        return visible;
    }

    private void recordCloseSoloShot(boolean visible, boolean tipped) {
        if (hive == Hive.CLOSE) closeSoloFiredPreloadAtClose |= pickupIndex == 0;
        else if (tipped) closeSoloFinished = true;
        if (visible && hive == Hive.FAR) closeSoloSawFarTag = true;
    }

    // Close Solo parking Far shoots the Far Flower load from Far Park instead of Far Shot.
    private boolean shootsFromFarPark() {
        return isCloseSolo() && parkSide == Hive.FAR && hive == Hive.FAR && location == Stop.FAR_FLOWER;
    }

    // ---- Cycles ----

    private Command nextCycle() {
        if (closeSoloFinished || pickupIndex >= pickups.size() || !hasTimeForCycle()) return Command.NOOP;
        Hive next = isCloseSolo() ? Hive.FAR : plan.next(hive, mode);
        if (next == null) return Command.NOOP;
        hive = next;
        Pickup pickup = pickups.get(pickupIndex++);
        return sequential(collect(pickup), Commands.lazy(this::shootCollectedLoad));
    }

    private Command shootCollectedLoad() {
        boolean farPark = shootsFromFarPark();
        if (!farPark && !hasTimeForCycle()) return Command.NOOP;
        double shotMs = CLOSE_SOLO_SHOT_READY_TIMEOUT_MS + feedMs + tipObservationForShot() + FAR_PARK_SHOT_BUFFER_MS;
        return sequential(
                travelToShot(),
                Commands.lazy(() -> farPark && STOP_AFTER_MS - elapsedMs() < shotMs ? Command.NOOP : shoot(false)));
    }

    private boolean hasTimeForCycle() {
        return elapsedMs() < STOP_AFTER_MS - MIN_TIME_FOR_CYCLE_MS;
    }

    private Command collect(Pickup pickup) {
        boolean garden = pickup == Pickup.GARDEN;
        Stop stop = TwoTipRoutes.pickup(pickup);
        return sequential(
                Commands.instant(() -> {
                    status = "Collecting " + pickup;
                    robot.ramp.setRaised(garden);
                    robot.transfer.setFeeding(false);
                    robot.turret.stopImmediately();
                    robot.intake.restart();
                }),
                travel(stop),
                // The garden gets a second pass.
                garden ? sequential(travel(Stop.GARDEN_PREP), travel(Stop.GARDEN), Commands.waitMs(GARDEN_DWELL_MS))
                        : Commands.lazy(() -> finishFlowerIntake(stop)));
    }

    // At the flower, back up 3 in and drive back in once with the intake running, then finish the dwell.
    private Command finishFlowerIntake(Stop flower) {
        Pose planned = TwoTipRoutes.transformPose(flower.pose, alliance);
        Pose pickupPose = follower.pose();
        if (pickupPose.distance(planned) > FLOWER_ADJUSTMENT_RANGE_INCHES) return Commands.waitMs(collectionDwellMs);

        double heading = planned.heading();
        Pose backupPose = new Pose(pickupPose.x() - FLOWER_BACKUP_INCHES * Math.cos(heading),
                pickupPose.y() - FLOWER_BACKUP_INCHES * Math.sin(heading), pickupPose.heading());
        long startedAtPickup = System.nanoTime();
        return sequential(
                followPath(robot.drivetrain.followPath(slowLine(pickupPose, backupPose)), flower + " backup"),
                Commands.lazy(() -> followPath(robot.drivetrain.followPath(slowLine(follower.pose(), pickupPose),
                        (long) flowerStallMs, FLOWER_STALL_RANGE_INCHES), flower + " return")),
                Commands.lazy(() -> {
                    double spentMs = (System.nanoTime() - startedAtPickup) / 1e6;
                    return Commands.waitMs(Math.max(Math.min(collectionDwellMs, FLOWER_RETURN_SETTLE_MS),
                            collectionDwellMs - spentMs));
                }));
    }

    private static Path slowLine(Pose from, Pose to) {
        return slow(Paths.line(from, to).linear(from, to));
    }

    private Command travelToShot() {
        Stop shot = shootsFromFarPark() ? Stop.FAR_PARK : TwoTipRoutes.shooting(hive);
        return sequential(
                Commands.instant(() -> aimAt(targetHive(), TwoTipRoutes.transformPose(shot.pose, alliance))),
                travel(shot));
    }

    private Command park() {
        return sequential(
                Commands.instant(() -> {
                    status = "Parking (" + parkSide + ")";
                    robot.transfer.setFeeding(false);
                    robot.turret.stopImmediately();
                }),
                travel(TwoTipRoutes.park(parkSide)));
    }

    private Command travel(Stop destination) {
        return Commands.lazy(() -> location == destination ? Command.NOOP
                : sequential(routes.between(location, destination).stream()
                        .map(this::travelLeg)
                        .toArray(Command[]::new)));
    }

    private Command travelLeg(TwoTipRoutes.Leg leg) {
        return Commands.lazy(() -> {
            Path path = leg.path(follower.pose(), alliance);
            Command drive;
            if (leg.to == Stop.GARDEN) {
                drive = robot.drivetrain.followPath(slow(path), (long) gardenWallStallMs, gardenWallApproachRangeInches);
            } else if (leg.to == Stop.FAR_FLOWER || leg.to == Stop.SIDE_FLOWER) {
                drive = robot.drivetrain.followPath(slow(path), (long) flowerStallMs, FLOWER_STALL_RANGE_INCHES);
            } else {
                drive = robot.drivetrain.followPath(path);
            }
            return sequential(followPath(drive, leg.to.toString()), Commands.instant(() -> location = leg.to));
        });
    }

    private static Path slow(Path path) {
        return path.with(Constants.foresightConfig.maxVelocityConstraint.at(PICKUP_SPEED_IN_PER_SEC));
    }

    private double elapsedMs() { return (System.nanoTime() - startedNanos) / 1e6; }

    @Override
    public void periodic() {
        if (isCloseSolo() && hive == Hive.FAR && !closeSoloSawFarTag) closeSoloSeesTarget();
        super.periodic();
    }

    @Override
    protected void addAutoTelemetry() {
        telemetry.addData("Modular auto", status);
        telemetry.addData("Hive attempts", plan.summary());
    }
}
