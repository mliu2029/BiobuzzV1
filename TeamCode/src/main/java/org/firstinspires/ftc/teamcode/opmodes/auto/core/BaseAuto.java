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
import org.firstinspires.ftc.teamcode.util.Calculations;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.SolversScopeLog;

public abstract class BaseAuto extends NextOpMode {
    protected final Robot robot;
    protected Follower follower;
    private String currentPath = "Ready";
    private long lastTelemetryNanos;
    private Alliance logAlliance;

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

    // Aims at the hive (odometry plus Limelight) and spins the flywheel up for a shot from shotPose.
    protected final void aimAt(HiveTarget target, Pose shotPose) {
        robot.turret.useOdometryAim(follower::pose, target);
        robot.turret.setOdometryVisionEnabled(true);
        robot.shooter.setVelocity(Calculations.teleOpFlywheelRPM(target.distanceTo(shotPose)));
    }

    protected final void startAuto(Alliance alliance, Pose startPose) {
        robot.initialize(hardwareMap, alliance, null, startPose);
        OpModeStorage.startAutonomous(alliance, startPose, robot.turret.getEncoderZeroTicks());
        follower = robot.pedro.follower();
        lastTelemetryNanos = 0;
        logAlliance = alliance;
        SolversScopeLog.start(getClass().getSimpleName());
    }

    @Override
    public void periodic() {
        if (follower == null) return;
        SolversScopeLog.beforeLoop();
        try {
            autoPeriodic();
        } finally {
            SolversScopeLog.afterLoop(robot, logAlliance);
        }
    }

    private void autoPeriodic() {
        Pose pose = follower.pose();
        OpModeStorage.saveAutonomousPose(pose);
        long now = System.nanoTime();
        if (lastTelemetryNanos != 0 && now - lastTelemetryNanos < 200_000_000L) return;
        lastTelemetryNanos = now;
        addAutoTelemetry();
        Telemetry.log("Drive/Path", currentPath);
        Telemetry.log("Drive/Pose", pose);
        telemetry.addData("Auto position (X / Y in)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("Auto heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Turret ticks / power", "%d / %.3f",
                robot.turret.getEncoderTicks(), robot.turret.getPower());
        telemetry.addData("Turret deg (actual / target / PID error)", "%.2f / %.2f / %.2f",
                robot.turret.getDegrees(), robot.turret.getTargetDegrees(), robot.turret.getPidErrorDegrees());
        telemetry.update();
    }

    // Lines for subclasses to add. Called only when telemetry is about to update, so lines don't
    // stack up between the 200 ms updates.
    protected void addAutoTelemetry() { }

    @Override
    public void end() {
        try {
            robot.stopImmediately();
        } finally {
            SolversScopeLog.stop();
        }
    }
}
