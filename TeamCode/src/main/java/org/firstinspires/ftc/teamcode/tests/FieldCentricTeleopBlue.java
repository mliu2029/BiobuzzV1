package org.firstinspires.ftc.teamcode.tests;

import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;

@NextTeleop(name = "Field Centric TeleOp Blue", group = "Tuning")
public class FieldCentricTeleopBlue extends FieldCentricDrive {
    public FieldCentricTeleopBlue(Robot robot) {
        super(robot, Alliance.BLUE);
    }
}
