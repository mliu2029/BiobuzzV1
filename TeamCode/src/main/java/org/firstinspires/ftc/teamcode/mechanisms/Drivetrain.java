package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.v2.pedro.PedroMechanism;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
public class Drivetrain {
    public static int pathMaxDurationMs = 5000;

    private final PedroMechanism pedro;
    private boolean fieldCentric = false;
    // Field heading (rad) pointing away from the driver station: 0 for red (X = 0 wall), PI for blue.
    private double fieldForwardHeading = 0;

    public Drivetrain(PedroMechanism pedro) {
        this.pedro = pedro;
    }

    public void initialize(Pose startingPose) {
        stopImmediately();
        pedro.follower().setPose(startingPose);
    }

    public Command drive(CommandGamepad driver) {
        return pedro.infinite(() -> {
                    DrivePowers powers = driverPowers(driver);
                    if (fieldCentric) powers = toRobotFrame(powers, pedro.follower().pose().heading());
                    pedro.follower().manual(powers);
                })
                .setEnd(condition -> stopImmediately());
    }

    public void setAlliance(Alliance alliance) {
        fieldForwardHeading = alliance == Alliance.BLUE ? Math.PI : 0;
    }

    public void toggleFieldCentric() {
        fieldCentric = !fieldCentric;
    }

    public boolean isFieldCentric() {
        return fieldCentric;
    }

    private DrivePowers toRobotFrame(DrivePowers powers, double heading) {
        double angle = heading - fieldForwardHeading;
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        double forward = powers.forward() * cos + powers.strafe() * sin;
        double strafe = -powers.forward() * sin + powers.strafe() * cos;
        return new DrivePowers(forward, strafe, powers.turn());
    }

    public static DrivePowers driverPowers(CommandGamepad driver) {
        return new DrivePowers(-driver.rightStickY().getValue(), -driver.rightStickX().getValue(),
                -driver.leftStickX().getValue()*.75 );
    }

    public Command followPath(Path path) {
        return followPath(path, 0, 0);
    }

    // Also ends once the robot sits still (moves < 1 in) within nearEndDistanceInches of the end for
    // nearEndMs. Used when driving into a wall or game element, where the path can't finish on its own.
    public Command followPath(Path path, long nearEndMs, double nearEndDistanceInches) {
        Follower follower = pedro.follower();
        Pose endPose = path.endPose();
        long[] startedNanos = new long[1];
        long[] stillSinceNanos = new long[1];
        Pose[] stillPose = new Pose[1];
        return Command.build()
                .setStart(() -> {
                    startedNanos[0] = System.nanoTime();
                    stillSinceNanos[0] = 0;
                    follower.follow(path);
                })
                .setDone(() -> {
                    if (pathFinished(follower)) return true;
                    long now = System.nanoTime();
                    if (now - startedNanos[0] >= pathMaxDurationMs * 1_000_000L) return true;
                    Pose pose = follower.pose();
                    if (nearEndMs <= 0 || pose.distance(endPose) > nearEndDistanceInches) {
                        stillSinceNanos[0] = 0;
                        return false;
                    }
                    if (stillSinceNanos[0] == 0 || pose.distance(stillPose[0]) >= 1.0) {
                        stillSinceNanos[0] = now;
                        stillPose[0] = pose;
                    }
                    return now - stillSinceNanos[0] >= nearEndMs * 1_000_000L;
                })
                .setEnd(condition -> {
                    if (!pathFinished(follower)) stopImmediately();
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
