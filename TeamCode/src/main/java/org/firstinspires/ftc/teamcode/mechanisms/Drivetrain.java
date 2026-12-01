package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.v2.pedro.PedroMechanism;

public class Drivetrain {
    private static final long PATH_TIMEOUT_NANOS = 5_000_000_000L;

    public enum PathResult { NOT_STARTED, RUNNING, COMPLETED, TIMED_OUT, CANCELLED }

    private final PedroMechanism pedro;
    private long pathStartedNanos;
    private PathResult pathResult = PathResult.NOT_STARTED;

    public Drivetrain(PedroMechanism pedro) {
        this.pedro = pedro;
    }

    public void initialize(Pose startingPose) {
        stopImmediately();
        pedro.follower().setPose(startingPose);
        pathResult = PathResult.NOT_STARTED;
    }

    public Command drive(CommandGamepad driver) {
        return pedro.infinite(() -> pedro.follower().manual(driverPowers(driver)))
                .setEnd(condition -> stopImmediately());
    }

    public Command driveFieldCentric(CommandGamepad driver, double driverForwardHeading) {
        return pedro.infinite(() -> {
            Follower follower = pedro.follower();
            follower.manual(ManualDrive.fieldCentric(
                    driverPowers(driver), follower.pose().heading() - driverForwardHeading));
        }).setEnd(condition -> stopImmediately());
    }

    public static DrivePowers driverPowers(CommandGamepad driver) {
        return new DrivePowers(-driver.leftStickY().getValue(), -driver.leftStickX().getValue(),
                -driver.rightStickX().getValue() * 0.75);
    }

    public PathResult getLastPathResult() {
        return pathResult;
    }

    public Command followPath(Path path) {
        Follower follower = pedro.follower();
        return Command.build()
                .setStart(() -> {
                    pathResult = PathResult.RUNNING;
                    pathStartedNanos = System.nanoTime();
                    follower.follow(path);
                })
                .setDone(() -> pathFinished(follower)
                        || System.nanoTime() - pathStartedNanos >= PATH_TIMEOUT_NANOS)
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

    private static boolean pathFinished(Follower follower) {
        return follower.atParametricEnd() && !follower.isBusy();
    }

    public void stopImmediately() {
        Follower follower = pedro.follower();
        follower.stop();
        follower.drivetrain.stop(true);
    }
}
