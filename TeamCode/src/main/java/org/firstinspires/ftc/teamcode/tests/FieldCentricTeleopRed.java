package org.firstinspires.ftc.teamcode.tests;

import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;

@NextTeleop(name = "Field Centric TeleOp Red", group = "Tuning")
public class FieldCentricTeleopRed extends FieldCentricDrive {
    public FieldCentricTeleopRed(Robot robot) {
        super(robot, Alliance.RED);
    }
}
