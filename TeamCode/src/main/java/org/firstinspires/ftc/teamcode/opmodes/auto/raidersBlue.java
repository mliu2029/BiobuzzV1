package org.firstinspires.ftc.teamcode.opmodes.auto;

import dev.nextftc.robot.opmode.NextAutonomous;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.HiveTarget;

@NextAutonomous(name = "raiders auto blu", group = "Auto")
public class raidersBlue extends RedTipAndParkAuto {
    public raidersBlue(Robot robot) {
        super(robot, Alliance.BLUE, HiveTarget.BLUE_FAR);
    }
}
