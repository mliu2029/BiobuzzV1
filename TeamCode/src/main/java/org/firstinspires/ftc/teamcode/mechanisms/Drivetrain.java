package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import dev.nextftc.robot.Mechanism;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Drivetrain implements Mechanism {
    private static final double PATH_TIMEOUT_MS = 5000;
    private static final double TRAINING_WHEELS_POWER = 0.5;

    public Drivetrain() { }
    private Follower follower;
    private boolean trainingWheelsEnabled;

    public void initialize(HardwareMap hardwareMap) {
        trainingWheelsEnabled = false;
        follower = Constants.create(hardwareMap);
        stopImmediately();
    }

    public Follower getFollower() {
        return follower;
    }

    public void setTrainingWheelsEnabled(boolean enabled) {
        trainingWheelsEnabled = enabled;
    }

    public boolean isTrainingWheelsEnabled() {
        return trainingWheelsEnabled;
    }

    public Command drive(Gamepad gamepad) {
        return infinite(() -> {
            double forward = -gamepad.right_stick_y;
            double strafe = -gamepad.right_stick_x;
            double turn = -gamepad.left_stick_x * 0.75;
            // Normalize before scaling so combined inputs cannot exceed 50% wheel power.
            double scale = trainingWheelsEnabled
                    ? TRAINING_WHEELS_POWER / Math.max(1,
                            Math.abs(forward) + Math.abs(strafe) + Math.abs(turn))
                    : 1;
            follower.manual(forward * scale, strafe * scale, turn * scale);
            follower.update();
        })
                .setEnd(condition -> stopImmediately());
    }
    public Command relocalize() {
        return Commands.instant(() -> follower.setPose(new Pose(8, 8, 0)));
    }

    public Command followPath(Path path) {
        return PedroCommands.follow(follower, path)
                .setDone(() -> follower.atParametricEnd() && !follower.isBusy())
                .setEnd(condition -> {
                    // A timeout interrupts this command; stop the old path before moving on.
                    if (condition != EndCondition.NATURALLY) {
                        stopImmediately();
                    }
                })
                .requiring(this)
                .raceWith(Commands.waitMs(PATH_TIMEOUT_MS));
    }

    public void stopImmediately() {
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
    }
}
