package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipRoutes;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.TurretConfig;

@Configurable
@NextTeleop(name = "Velocity PID Tuning", group = "Tuning")
public class VelocityPidTuning extends NextOpMode {
    private static final Pose DEFAULT_RED_START = TwoTipRoutes.Stop.CLOSE_START.pose;

    public static double kP = Shooter.kP;
    public static double kS = Shooter.kS;
    public static double kV = Shooter.kV;
    public static double targetVelocity = 0.0;
    public static boolean bangBangEnabled = Shooter.bangBangEnabled;
    public static double bangBangThresholdRPM = Shooter.bangBangThresholdRPM;
    public static double bangBangPower = Shooter.bangBangPower;

    public static double rollerKP = Transfer.kP;
    public static double rollerKI = Transfer.kI;
    public static double rollerKD = Transfer.kD;
    public static double rollerKV = Transfer.kV;
    public static double rollerTargetVelocity = Transfer.rollerDefaultRPM;

    public static boolean runIntake = false;
    public static boolean openTransfer = false;
    public static boolean blueAlliance = false;
    public static double redStartX = DEFAULT_RED_START.x();
    public static double redStartY = DEFAULT_RED_START.y();
    public static double redStartHeadingDegrees = Math.toDegrees(DEFAULT_RED_START.heading());

    private final Robot robot;
    private Alliance alliance;
    private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

    public VelocityPidTuning(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        runIntake = false;
        openTransfer = false;
        panelsTelemetry.setUpdateInterval(100);
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void start() {
        alliance = blueAlliance ? Alliance.BLUE : Alliance.RED;
        Pose redStart = new Pose(redStartX, redStartY, Math.toRadians(redStartHeadingDegrees));
        robot.initialize(hardwareMap, null, null, TwoTipRoutes.transformPose(redStart, alliance));
    }

    @Override
    public void periodic() {
        robot.shooter.setVelocityConstants(kP, kS, kV);
        robot.shooter.setBangBang(bangBangEnabled, bangBangThresholdRPM, bangBangPower);
        robot.shooter.setVelocity(targetVelocity);
        robot.transfer.setRollerVelocityConstants(rollerKP, rollerKI, rollerKD, rollerKV);
        robot.transfer.setRollerVelocity(rollerTargetVelocity);
        robot.transfer.setFeeding(openTransfer);
        robot.intake.setPower(runIntake || openTransfer ? 1 : 0);

        Pose pose = robot.pedro.follower().pose();
        HiveTarget hive = alliance.targetForY(pose.y(), TurretConfig.halfwayY);
        panelsTelemetry.addData("Hive", hive.name());
        panelsTelemetry.addData("Hive distance (in)", hive.distanceTo(pose));
        panelsTelemetry.addData("Target Velocity (RPM)", robot.shooter.getTargetVelocity());
        panelsTelemetry.addData("Flywheel Velocity (RPM)", robot.shooter.getFlywheelVelocity());
        panelsTelemetry.addData("Flywheel Power", robot.shooter.getFlywheelPower());
        panelsTelemetry.addData("Flywheel Mode", robot.shooter.isBangBangActive() ? "BB" : "PID");
        panelsTelemetry.addData("Roller Target Velocity (RPM)", robot.transfer.getTargetVelocity());
        panelsTelemetry.addData("Roller Velocity (RPM)", robot.transfer.getRollerVelocity());
        panelsTelemetry.addData("Roller Power", robot.transfer.getRollerPower());
        panelsTelemetry.addData("Transfer", robot.transfer.getStatus());
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void end() {
        robot.stopImmediately();
    }
}
