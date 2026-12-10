package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import dev.nextftc.robot.opmode.NextAutonomous;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.opmodes.auto.core.BaseAuto;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.HiveTipDetector;

// Wait, drive to the shot, fire the preload, watch for a tip, then park at 25 s.
@NextAutonomous(name = "raiders auto RED", group = "Auto")
public class RedTipAndParkAuto extends BaseAuto {
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose START = POSES.of(64.6056, 133.3074, 90);
    private static final Pose SHOT = POSES.of(60.173, 9.2288, 90);
    private static final Pose PARK_CONTROL = POSES.of(22.3298, 24.8006, 0);
    private static final Pose PARK = POSES.of(12.1749, 96.1556, 0);
    private static final int START_DELAY_MS = 7500;
    private static final int PARK_AT_MS = 25_000;
    private static final int FEED_MS = 3_000;
    private static final int TIP_OBSERVATION_MS = 300;

    private final Alliance alliance;
    private final HiveTarget target;
    private long startedNanos;
    private HiveTipDetector tipDetector;
    private String status = "Ready";

    public RedTipAndParkAuto(Robot robot) {
        this(robot, Alliance.RED, HiveTarget.RED_CLOSE);
    }

    protected RedTipAndParkAuto(Robot robot, Alliance alliance, HiveTarget target) {
        super(robot);
        this.alliance = alliance;
        this.target = target;
        robot.prepareForInit(hardwareMap);
    }

    @Override
    public void start() {
        startedNanos = System.nanoTime();
        startAuto(alliance, START);
        status = "Driving to shot";
        sequential(
                Commands.waitMs(START_DELAY_MS),
                followPath(Paths.line(START, SHOT).linear(START, SHOT), "1 - Shoot position"),
                shoot()
        ).until(this::isParkTime)
                .then(Commands.instant(robot::stopImmediately),
                        Commands.waitUntil(this::isParkTime),
                        Commands.lazy(this::park))
                .schedule();
    }

    private Command shoot() {
        return sequential(
                Commands.instant(() -> {
                    status = "Aiming";
                    robot.drivetrain.stopImmediately();
                    aimAt(target, follower.pose());
                }),
                Commands.waitUntil(() -> robot.turret.isAligned() && robot.turret.isVisionAligned()
                        && robot.shooter.isReady()),
                Commands.instant(() -> {
                    status = "Shooting preload";
                    tipDetector = new HiveTipDetector(target);
                    robot.transfer.setFeeding(true);
                    robot.intake.restart();
                }),
                Commands.waitMs(FEED_MS),
                Commands.instant(() -> {
                    robot.transfer.stopImmediately();
                    robot.intake.stopImmediately();
                    status = "Checking for a tip";
                }),
                Commands.waitMs(TIP_OBSERVATION_MS).raceWith(Commands.waitUntil(() -> tipDetector.tipped())),
                Commands.instant(() -> status = "Waiting to park at 25 s"));
    }

    private Command park() {
        status = "Parking";
        Pose current = follower.pose();
        Pose from = POSES.of(current.x(), current.y(), 0);
        return followPath(Paths.curve(from, PARK_CONTROL, PARK).linear(from, PARK), "2 - Park");
    }

    private boolean isParkTime() {
        return (System.nanoTime() - startedNanos) / 1e6 >= PARK_AT_MS;
    }

    @Override
    public void periodic() {
        if (tipDetector != null) tipDetector.update(robot.limelight.getLatestResult(), System.nanoTime());
        super.periodic();
    }

    @Override
    protected void addAutoTelemetry() {
        telemetry.addData("Status", status);
        telemetry.addData("Tip detection", tipDetector == null ? "Waiting for tag" : tipDetector.state());
    }
}
