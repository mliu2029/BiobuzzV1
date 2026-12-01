package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Hive;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipRoutes;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

abstract class FieldCentricDrive extends MainTeleOp {
    private final double driverForwardHeading;

    protected FieldCentricDrive(Robot robot, Alliance alliance) {
        super(robot, alliance);
        driverForwardHeading = alliance == Alliance.RED ? 0.0 : Math.PI;
    }

    @Override
    protected Pose getStartingPose() {
        Alliance alliance = getAlliance();
        Pose autoPose = OpModeStorage.getAutonomousEndPose(alliance);
        return autoPose != null ? autoPose : TwoTipRoutes.startPose(Hive.CLOSE, alliance);
    }

    @Override
    protected void startDrive() {
        robot.drivetrain.driveFieldCentric(driver, driverForwardHeading).schedule();
    }
}
