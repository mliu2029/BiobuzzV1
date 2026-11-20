package org.firstinspires.ftc.teamcode.opmodes.teleop;

import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.data.Alliance;

@NextTeleop(name = "training whele red", group = "BioBuzz")
public class trainingWheelsRed extends baseTeleop {
    public trainingWheelsRed(Robot robot) {
        super(robot, Alliance.RED, true);
    }
}
