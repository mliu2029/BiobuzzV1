package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.util.HiveTarget.RED_CLOSE;
import static org.firstinspires.ftc.teamcode.util.HiveTarget.RED_FAR;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import dev.nextftc.robot.opmode.NextAutonomous;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain.PathResult;
import org.firstinspires.ftc.teamcode.opmodes.auto.core.BaseAuto;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Calculations;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.TurretConfig;

@NextAutonomous(name = "red 3 tip?", group = "Testing")
public class RedThreeTipAutoTest extends BaseAuto {
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose START = POSES.of(37.8680, 7.9832, 180);
    private static final Pose GARDEN = POSES.of(10.3030, 8.1399, 180);
    private static final Pose FIRST_FAR_SHOT = POSES.of(27.6475, 128.6721, 290);
    private static final Pose FAR_FLOWER_APPROACH = POSES.of(46.9102, 124.2383, 90);
    private static final Pose FAR_FLOWER = POSES.of(46.6308, 128.4755, 90);
    private static final Pose SECOND_FAR_SHOT = POSES.of(26.2858, 127.9840, 290);
    private static final Pose ALLIANCE_PRELOADS = POSES.of(7.1295, 96.9468, 270);
    private static final Pose BOX_SHOT = POSES.of(32.6296, 15.5235, 50);
    private static final Pose SIDE_FLOWER_APPROACH = POSES.of(23.4166, 46.3973, 180);
    private static final Pose SIDE_FLOWER = POSES.of(13.1054, 46.9535, 180);
    private static final Pose FINAL_SHOT = POSES.of(48.4645, 12.1912, 90);
    private static final Pose PARK = POSES.of(15.9251, 93.9437, 0);

    private static final int FEED_MS = 1000;
    private static final int READY_TIMEOUT_MS = 1500;
    private static final int AUTO_LIMIT_MS = 30_000;

    private long startNanos;
    private int shotAttempt;
    private int completedFeeds;
    private HiveTarget target;
    private String status = "Ready";
    private String lastShot = "None";

    public RedThreeTipAutoTest(Robot robot) {
        super(robot);
        robot.prepareForInit(hardwareMap);
        telemetry.addData("Red start (in / deg)", "%.2f / %.2f / %.0f",
                START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.addLine("Center turret before START. Shoot preload, then paths 2, 5, 7 and 10.");
        telemetry.update();
    }

    @Override
    public void start() {
        if (!startAuto(Alliance.RED, START)) return;
        startNanos = System.nanoTime();
        robot.limelight.setPipeline(TurretConfig.pipeline);
        robot.turret.setOdometryVisionEnabled(true);

        sequential(
                initAuto(),
                prepareShot(RED_CLOSE, START),
                shoot(),
                collect(true, RED_FAR, FIRST_FAR_SHOT),
                followPath(Paths.line(START, GARDEN).constant(GARDEN), "1 - Bottom-left four balls"),
                followPath(Paths.curve(GARDEN, POSES.of(35.8691, 100.4940, 0), FIRST_FAR_SHOT)
                        .linear(GARDEN, FIRST_FAR_SHOT), "2 - Far shot"),
                shoot(),
                collect(false, RED_FAR, SECOND_FAR_SHOT),
                followPath(Paths.line(FIRST_FAR_SHOT, FAR_FLOWER_APPROACH)
                        .linear(FIRST_FAR_SHOT, FAR_FLOWER_APPROACH), "3 - Far flower approach"),
                followPath(Paths.line(FAR_FLOWER_APPROACH, FAR_FLOWER).constant(FAR_FLOWER), "4 - Far flower"),
                followPath(Paths.curve(FAR_FLOWER, POSES.of(37.5306, 120.6758, 0), SECOND_FAR_SHOT)
                        .linear(FAR_FLOWER, SECOND_FAR_SHOT), "5 - Far shot"),
                shoot(),
                collect(true, RED_CLOSE, BOX_SHOT),
                followPath(Paths.line(SECOND_FAR_SHOT, ALLIANCE_PRELOADS).constant(ALLIANCE_PRELOADS),
                        "6 - Red-box alliance preloads"),
                followPath(Paths.curve(ALLIANCE_PRELOADS, POSES.of(12.0689, 90.5159, 0), BOX_SHOT)
                        .linear(ALLIANCE_PRELOADS, BOX_SHOT), "7 - Close shot"),
                shoot(),
                collect(false, RED_CLOSE, FINAL_SHOT),
                followPath(Paths.line(BOX_SHOT, SIDE_FLOWER_APPROACH)
                        .linear(BOX_SHOT, SIDE_FLOWER_APPROACH), "8 - Side flower approach"),
                followPath(Paths.line(SIDE_FLOWER_APPROACH, SIDE_FLOWER).constant(SIDE_FLOWER), "9 - Side flower"),
                followPath(Paths.line(SIDE_FLOWER, FINAL_SHOT).linear(SIDE_FLOWER, FINAL_SHOT), "10 - Close shot"),
                shoot(),
                Commands.instant(() -> {
                    status = "Parking";
                    robot.ramp.setRaised(true);
                    robot.intake.stopImmediately();
                    robot.shooter.stopImmediately();
                    robot.turret.stopImmediately();
                }),
                followPath(Paths.curve(FINAL_SHOT, POSES.of(1.6282, 46.3063, 0),
                        POSES.of(11.7508, 96.0662, 0), PARK).linear(FINAL_SHOT, PARK), "11 - Park")
        ).until(() -> timeExpired() || pathFailed()).then(Commands.instant(() -> {
            if (timeExpired()) status = "30-second limit reached";
            else if (pathFailed()) status = "Path stopped: " + robot.drivetrain.getLastPathResult();
            else status = "Parked";
            robot.stopImmediately();
        })).schedule();
    }

    private Command prepareShot(HiveTarget hive, Pose shootingPose) {
        return Commands.instant(() -> {
            target = hive;
            robot.turret.useOdometryAim(robot.pedro.follower()::pose, hive);
            setShotSpeed(shootingPose);
        });
    }

    private void setShotSpeed(Pose pose) {
        robot.shooter.setVelocity(Calculations.velocity(Math.hypot(target.x - pose.x(), target.y - pose.y())));
    }

    private Command collect(boolean rampRaised, HiveTarget nextHive, Pose nextShot) {
        return sequential(Commands.instant(() -> {
            status = "Collecting";
            robot.transfer.setFeeding(false);
            robot.ramp.setRaised(rampRaised);
            robot.intake.restart();
        }), prepareShot(nextHive, nextShot));
    }

    private boolean readyToFeed() {
        return robot.shooter.isReady() && robot.turret.isAligned()
                && target.acceptsTag(robot.turret.getVisionTagId());
    }

    private Command shoot() {
        return sequential(
                Commands.instant(() -> {
                    shotAttempt++;
                    status = "Aiming at " + target;
                    robot.drivetrain.stopImmediately();
                    setShotSpeed(robot.pedro.follower().pose());
                }),
                Commands.waitUntil(this::readyToFeed).raceWith(Commands.waitMs(READY_TIMEOUT_MS)),
                Commands.lazy(() -> {
                    if (!readyToFeed()) return Commands.instant(() ->
                            lastShot = "#" + shotAttempt + " skipped: aim, tag or flywheel unavailable");
                    return sequential(
                            Commands.instant(() -> {
                                status = "Feeding " + target;
                                robot.transfer.setFeeding(true);
                                robot.intake.restart();
                            }),
                            Commands.waitMs(FEED_MS),
                            Commands.instant(() -> {
                                robot.transfer.setFeeding(false);
                                completedFeeds++;
                                lastShot = "#" + shotAttempt + " fed at " + target;
                            })
                    );
                })
        );
    }

    private boolean timeExpired() {
        return System.nanoTime() - startNanos >= AUTO_LIMIT_MS * 1_000_000L;
    }

    private boolean pathFailed() {
        PathResult result = robot.drivetrain.getLastPathResult();
        return result == PathResult.TIMED_OUT || result == PathResult.CANCELLED;
    }

    @Override
    public void periodic() {
        telemetry.addData("Status: ", status);
        telemetry.addData("Shot attempts / feeds completed", "%d / %d (of 5)", shotAttempt, completedFeeds);
        telemetry.addData("Last shot", lastShot);
        super.periodic();
    }
}
