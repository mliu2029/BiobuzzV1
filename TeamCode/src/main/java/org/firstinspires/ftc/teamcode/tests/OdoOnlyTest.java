package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import dev.nextftc.robot.triggers.CommandGamepad;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "pose test", group = "Tuning")
public class OdoOnlyTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.createFollower(hardwareMap);
        CommandGamepad driver = new CommandGamepad(gamepad1);
        waitForStart();
        if (isStopRequested()) return;

        follower.setPose(Pose.zero());
        try {
            while (opModeIsActive()) {
                follower.manual(Drivetrain.driverPowers(driver));
                follower.update();
                Pose pose = follower.pose();
                telemetry.addData("Pose (X / Y / heading)", "%.3f / %.3f in / %.1f deg",
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                telemetry.update();
            }
        } finally {
            follower.drivetrain.stop(true);
        }
    }
}
