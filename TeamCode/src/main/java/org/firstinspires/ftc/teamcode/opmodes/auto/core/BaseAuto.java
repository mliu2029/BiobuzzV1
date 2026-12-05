package org.firstinspires.ftc.teamcode.opmodes.auto.core;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.telemetry.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

public abstract class BaseAuto extends NextOpMode {
    // Leave room for ordinary tracking drift beyond the 141.5-inch route coordinate range.
    private static final double MIN_PLAUSIBLE_COORDINATE_IN = -8.0;
    private static final double MAX_PLAUSIBLE_COORDINATE_IN = 150.0;
    protected final Robot robot;
    protected Follower follower;
    private Alliance autoAlliance;
    private String currentPath = "Ready";
    private long lastTelemetryNanos;
    private boolean poseFault;

    protected BaseAuto(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        telemetry.setMsTransmissionInterval(200);
        telemetry.addData("Status", "Ready");
        telemetry.update();
    }

    public Command initAuto() {
        return sequential(
                Commands.instant(() -> currentPath = "Starting"),
                robot.shooter.runFlywheel,
                robot.ramp.up,
                robot.intake.runIntake
        );
    }

    public Command followPath(Path path, String name) {
        return followPath(robot.drivetrain.followPath(path), name);
    }

    protected final Command followPath(Command drive, String name) {
        return sequential(
                Commands.instant(() -> currentPath = name),
                drive
        );
    }

    protected final boolean startAuto(Alliance alliance, Pose startPose) {
        OpModeStorage.clearAutonomousEndState();
        robot.initialize(hardwareMap, alliance, null, startPose);
        OpModeStorage.saveAutonomousTurretZero(alliance, robot.turret.getEncoderZeroTicks());
        boolean confirmed = robot.drivetrain.confirmStartingPose(startPose);
        Follower driveFollower = robot.pedro.follower();
        Pose measured = driveFollower.pose();
        telemetry.addData("Auto start pose", "%s | expected %.1f / %.1f / %.1f° | Pinpoint %.1f / %.1f / %.1f°",
                confirmed ? "Confirmed" : "Mismatch",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()),
                measured.x(), measured.y(), Math.toDegrees(measured.heading())).setRetained(true);
        if (!confirmed) {
            robot.stopImmediately();
            telemetry.addLine("Auto stopped before moving: Pinpoint did not confirm the start pose.");
            telemetry.update();
            return false;
        }
        autoAlliance = alliance;
        follower = driveFollower;
        poseFault = false;
        OpModeStorage.saveAutonomousEndState(autoAlliance, measured);
        lastTelemetryNanos = 0;
        return true;
    }

    @Override
    public void periodic() {
        if (follower == null) return;
        Pose pose = follower.pose();
        if (!Thread.currentThread().isInterrupted() && !hasPoseFault()) {
            OpModeStorage.saveAutonomousEndState(autoAlliance, pose);
        }
        long now = System.nanoTime();
        if (lastTelemetryNanos != 0 && now - lastTelemetryNanos < 200_000_000L) return;
        lastTelemetryNanos = now;
        Telemetry.log("Drive/Path", currentPath);
        Telemetry.log("Drive/Pose", pose);
        telemetry.addData("Auto position (X / Y in)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("Auto heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Turret encoder", robot.turret.getEncoderConfigurationStatus());
        telemetry.addData("Turret ticks / power", "%d / %.3f",
                robot.turret.getEncoderTicks(), robot.turret.getPower());
        telemetry.addData("Turret deg (actual / target / PID error)", "%.2f / %.2f / %.2f",
                robot.turret.getDegrees(), robot.turret.getTargetDegrees(), robot.turret.getPidErrorDegrees());
        telemetry.update();
    }

    protected final boolean hasPoseFault() {
        if (follower == null || poseFault) return poseFault;
        Pose pose = follower.pose();
        boolean resetOrigin = pose.x() == 0.0 && pose.y() == 0.0;
        if (resetOrigin || !isPlausibleCoordinate(pose.x()) || !isPlausibleCoordinate(pose.y())
                || !Double.isFinite(pose.heading())) {
            poseFault = true;
            OpModeStorage.markAutonomousOdometryFault();
            telemetry.addData("Auto odometry fault", "%s | X %.1f in / Y %.1f in | heading %.1f°",
                    currentPath, pose.x(), pose.y(), Math.toDegrees(pose.heading())).setRetained(true);
        }
        return poseFault;
    }

    private static boolean isPlausibleCoordinate(double coordinate) {
        return coordinate >= MIN_PLAUSIBLE_COORDINATE_IN && coordinate <= MAX_PLAUSIBLE_COORDINATE_IN;
    }

    @Override
    public void end() {
        robot.stopImmediately();
    }
}
