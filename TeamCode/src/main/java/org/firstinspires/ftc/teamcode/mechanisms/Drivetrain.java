package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.v2.pedro.PedroMechanism;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.util.Calculations;

@Configurable
public class Drivetrain {
    private static final int DEFAULT_PATH_STALL_TIMEOUT_MS = 2000;
    private static final int DEFAULT_PATH_MAX_DURATION_MS = 5000;
    public static volatile int pathStallTimeoutMs = DEFAULT_PATH_STALL_TIMEOUT_MS;
    public static volatile int pathMaxDurationMs = DEFAULT_PATH_MAX_DURATION_MS;
    private static final double PATH_PROGRESS_DISTANCE_IN = 1.0;
    private static final double PATH_PROGRESS_HEADING_DEGREES = 4.0;
    private static final long START_POSE_VERIFY_NANOS = 300_000_000L;
    private static final long START_POSE_SAMPLE_MS = 20;

    public enum PathResult { NOT_STARTED, RUNNING, COMPLETED, TIMED_OUT, CANCELLED }

    private final PedroMechanism pedro;
    private long pathStartedNanos;
    private long pathStallTimeoutNanos;
    private long pathMaxDurationNanos;
    private long lastPathProgressNanos;
    private long nearEndSinceNanos;
    private Pose lastPathProgressPose;
    private PathResult pathResult = PathResult.NOT_STARTED;

    public Drivetrain(PedroMechanism pedro) {
        this.pedro = pedro;
    }

    public void initialize(Pose startingPose) {
        stopImmediately();
        pedro.follower().setPose(startingPose);
        pathResult = PathResult.NOT_STARTED;
    }

    public boolean confirmStartingPose(Pose startingPose) {
        Follower follower = pedro.follower();
        long started = System.nanoTime();
        boolean previousSampleMatched = false;
        while (!Thread.currentThread().isInterrupted()
                && System.nanoTime() - started < START_POSE_VERIFY_NANOS) {
            // Read the localizer directly so this checks the device before driving can start.
            follower.localizer.update();
            Pose measured = follower.pose();
            boolean matches = measured.distance(startingPose) <= 0.5
                    && Math.abs(Calculations.normalize(Math.toDegrees(
                            measured.heading() - startingPose.heading()))) <= 2.0;
            if (matches && previousSampleMatched) return true;
            if (!matches) follower.setPose(startingPose);
            previousSampleMatched = matches;
            try {
                Thread.sleep(START_POSE_SAMPLE_MS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
                return false;
            }
        }
        if (!Thread.currentThread().isInterrupted()) follower.localizer.update();
        return false;
    }

    public Command drive(CommandGamepad driver, BooleanSupplier fieldCentric, double driverForwardHeading) {
        return pedro.infinite(() -> {
            Follower follower = pedro.follower();
            DrivePowers powers = driverPowers(driver);
            if (fieldCentric.getAsBoolean()) {
                powers = ManualDrive.fieldCentric(powers, follower.pose().heading() - driverForwardHeading);
            }
            follower.manual(powers);
        }).setEnd(condition -> stopImmediately());
    }

    public static DrivePowers driverPowers(CommandGamepad driver) {
        return new DrivePowers(-driver.rightStickY().getValue(), -driver.rightStickX().getValue(),
                -driver.leftStickX().getValue()*.75 );
    }

    public PathResult getLastPathResult() {
        return pathResult;
    }

    public Command followPath(Path path) {
        return followPath(path, 0, 0);
    }

    public Command followPath(Path path, long nearEndStallMs, double nearEndDistanceInches) {
        return followPath(path, 0, nearEndStallMs, nearEndDistanceInches);
    }

    public Command followPath(Path path, int stallTimeoutMs) {
        return followPath(path, stallTimeoutMs, 0, 0);
    }

    private Command followPath(Path path, int stallTimeoutMs, long nearEndStallMs, double nearEndDistanceInches) {
        Follower follower = pedro.follower();
        Pose endPose = nearEndStallMs > 0 ? path.endPose() : null;
        long nearEndStallNanos = nearEndStallMs * 1_000_000L;
        return Command.build()
                .setStart(() -> {
                    pathResult = PathResult.RUNNING;
                    int stallMs = stallTimeoutMs > 0 ? stallTimeoutMs : pathStallTimeoutMs;
                    int maxMs = pathMaxDurationMs;
                    pathStallTimeoutNanos = (stallMs > 0 ? stallMs : DEFAULT_PATH_STALL_TIMEOUT_MS) * 1_000_000L;
                    pathMaxDurationNanos = (maxMs > 0 ? maxMs : DEFAULT_PATH_MAX_DURATION_MS) * 1_000_000L;
                    pathStartedNanos = System.nanoTime();
                    lastPathProgressNanos = pathStartedNanos;
                    nearEndSinceNanos = 0;
                    lastPathProgressPose = follower.pose();
                    follower.follow(path);
                })
                .setDone(() -> pathFinished(follower)
                        || pathTimedOut(follower.pose(), System.nanoTime(),
                                endPose, nearEndDistanceInches, nearEndStallNanos))
                .setEnd(condition -> {
                    if (condition == EndCondition.NATURALLY && pathFinished(follower)) {
                        pathResult = PathResult.COMPLETED;
                        return;
                    }
                    pathResult = condition == EndCondition.NATURALLY ? PathResult.TIMED_OUT : PathResult.CANCELLED;
                    stopImmediately();
                })
                .requiring(pedro);
    }

    private boolean pathTimedOut(Pose pose, long nowNanos, Pose endPose,
                                 double nearEndDistanceInches, long nearEndStallNanos) {
        double headingChange = Calculations.normalize(Math.toDegrees(pose.heading() - lastPathProgressPose.heading()));
        if (pose.distance(lastPathProgressPose) >= PATH_PROGRESS_DISTANCE_IN
                || Math.abs(headingChange) >= PATH_PROGRESS_HEADING_DEGREES) {
            lastPathProgressPose = pose;
            lastPathProgressNanos = nowNanos;
        }
        if (nowNanos - lastPathProgressNanos >= pathStallTimeoutNanos
                || nowNanos - pathStartedNanos >= pathMaxDurationNanos) return true;

        if (endPose == null || !(pose.distance(endPose) <= nearEndDistanceInches)) {
            nearEndSinceNanos = 0;
            return false;
        }
        if (nearEndSinceNanos == 0) nearEndSinceNanos = nowNanos;
        return nowNanos - Math.max(lastPathProgressNanos, nearEndSinceNanos) >= nearEndStallNanos;
    }

    private static boolean pathFinished(Follower follower) {
        return follower.atParametricEnd() && !follower.isBusy();
    }

    public void stopImmediately() {
        Follower follower = pedro.follower();
        follower.stop();
        follower.drivetrain.stop(true);
    }
}
