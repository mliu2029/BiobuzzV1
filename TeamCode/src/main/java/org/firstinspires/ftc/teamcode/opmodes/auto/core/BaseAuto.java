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
    protected final Robot robot;
    protected Follower follower;
    private Alliance autoAlliance;
    private String currentPath = "Ready";
    private long lastTelemetryNanos;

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
        return sequential(
                Commands.instant(() -> currentPath = name),
                robot.drivetrain.followPath(path)
        );
    }

    protected final void startAuto(Alliance alliance, Pose startPose) {
        OpModeStorage.autonomousEndTurretDegrees = 0.0;
        robot.initialize(hardwareMap, alliance, 0.0, startPose);
        autoAlliance = alliance;
        follower = robot.pedro.follower();
        OpModeStorage.saveAutonomousEndPose(autoAlliance, startPose);
        lastTelemetryNanos = 0;
    }

    @Override
    public void periodic() {
        if (follower == null) return;
        Pose pose = follower.pose();
        if (!Thread.currentThread().isInterrupted()) {
            OpModeStorage.saveAutonomousEndPose(autoAlliance, pose);
        }
        long now = System.nanoTime();
        if (lastTelemetryNanos != 0 && now - lastTelemetryNanos < 200_000_000L) return;
        lastTelemetryNanos = now;
        Telemetry.log("Drive/Path", currentPath);
        Telemetry.log("Drive/Pose", pose);
        telemetry.addData("Measured pose (X / Y / heading)", "%.1f / %.3f in / %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret encoder", robot.turret.getEncoderConfigurationStatus());
        telemetry.addData("Turret ticks / power", "%d / %.3f",
                robot.turret.getEncoderTicks(), robot.turret.getPower());
        telemetry.addData("Turret deg (actual / target / PID error)", "%.2f / %.2f / %.2f",
                robot.turret.getDegrees(), robot.turret.getTargetDegrees(), robot.turret.getPidErrorDegrees());
        telemetry.update();
    }

    @Override
    public void end() {
        try {
            if (follower != null) {
                OpModeStorage.saveAutonomousEndPose(autoAlliance, follower.pose());
                OpModeStorage.saveAutonomousEndTurretDegrees(robot.turret.getDegrees());
            }
        } finally {
            robot.stopImmediately();
        }
    }
}
