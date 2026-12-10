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

// Shoot the far hive from the start, wait for a tip, cross to staging by 19 s, park at 25 s.
@NextAutonomous(name = "raiders backup", group = "Auto")
public class RaidersFarAuto extends BaseAuto {
    private static final PoseFactory POSES = PoseFactory.degrees();
    // The 16 x 14.05512 inch chassis starts one inch off the back wall and centerline.
    private static final Pose START = POSES.of(62.7, 132.5, 270);
    // Inset from the old shot endpoint to give the chassis room to turn into the park curve.
    private static final Pose STAGING = POSES.of(60.173, 12, 270);
    private static final Pose PARK_CONTROL = POSES.of(22.3298, 24.8006, 0);
    private static final Pose PARK = POSES.of(12.1749, 96.1556, 0);
    private static final HiveTarget TARGET = HiveTarget.RED_FAR;
    private static final int FEED_MS = 3_000;
    private static final int CROSS_BY_MS = 19_000;
    private static final int PARK_AT_MS = 25_000;

    private long startedNanos;
    private HiveTipDetector tipDetector;
    private String status = "Ready at Far start";

    public RaidersFarAuto(Robot robot) {
        super(robot);
        robot.prepareForInit(hardwareMap);
    }

    @Override
    public void start() {
        startedNanos = System.nanoTime();
        startAuto(Alliance.RED, START);
        aimAt(TARGET, START);
        status = "Waiting for a Far tag and shooter";

        sequential(
                Commands.waitUntil(() -> robot.turret.isAligned() && robot.turret.isVisionAligned()
                        && robot.shooter.isReady()),
                shoot()
        ).until(() -> elapsedMs() >= CROSS_BY_MS)
                .then(Commands.lazy(this::crossField),
                        Commands.waitUntil(() -> elapsedMs() >= PARK_AT_MS),
                        Commands.lazy(this::park))
                .schedule();
    }

    private Command shoot() {
        return sequential(
                Commands.instant(() -> {
                    status = "Shooting Far preload";
                    tipDetector = new HiveTipDetector(TARGET);
                    robot.transfer.setFeeding(true);
                    robot.intake.restart();
                }),
                Commands.waitMs(FEED_MS),
                Commands.instant(() -> {
                    robot.stopImmediately();
                    status = "Waiting for the Far hive to tip";
                }),
                Commands.waitUntil(() -> tipDetector.tipped()));
    }

    private Command crossField() {
        robot.stopImmediately();
        status = "Crossing to staging";
        Pose from = follower.pose();
        return followPath(Paths.line(from, STAGING).linear(from, STAGING), "Cross to staging");
    }

    private Command park() {
        status = "Parking";
        Pose from = follower.pose();
        return followPath(Paths.curve(from, PARK_CONTROL, PARK).linear(from, PARK), "Park");
    }

    private double elapsedMs() {
        return (System.nanoTime() - startedNanos) / 1e6;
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
