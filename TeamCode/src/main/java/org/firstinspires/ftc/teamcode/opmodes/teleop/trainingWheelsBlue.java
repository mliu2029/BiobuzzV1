package org.firstinspires.ftc.teamcode.opmodes.teleop;

import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.data.Alliance;

@NextTeleop(name = "training hweel blue", group = "BioBuzz")
public class trainingWheelsBlue extends baseTeleop {
    public trainingWheelsBlue(Robot robot) {
        super(robot, Alliance.BLUE, true);
    }
}
