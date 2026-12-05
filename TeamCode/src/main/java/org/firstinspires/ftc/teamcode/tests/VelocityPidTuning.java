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

    public static volatile double kP = Shooter.kP;
    public static volatile double kS = Shooter.kS;
    public static volatile double kV = Shooter.kV;
    public static volatile double targetVelocity = 0.0;
    public static volatile boolean bangBangEnabled = Shooter.bangBangEnabled;
    public static volatile double bangBangThresholdRPM = Shooter.bangBangThresholdRPM;
    public static volatile double bangBangPower = Shooter.bangBangPower;

    public static volatile double rollerKP = Transfer.kP;
    public static volatile double rollerKI = Transfer.kI;
    public static volatile double rollerKD = Transfer.kD;
    public static volatile double rollerKV = Transfer.kV;
    public static volatile double rollerTargetVelocity = Transfer.rollerDefaultRPM;

    public static volatile boolean runIntake = false;
    public static volatile boolean openTransfer = false;
    public static volatile boolean blueAlliance = false;
    public static volatile double redStartX = DEFAULT_RED_START.x();
    public static volatile double redStartY = DEFAULT_RED_START.y();
    public static volatile double redStartHeadingDegrees = Math.toDegrees(DEFAULT_RED_START.heading());

    private final Robot robot;
    private Alliance alliance;
    private boolean started;
    private boolean wasTransferOpen;
    private long lastTelemetryNanos;
    private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

    public VelocityPidTuning(Robot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        runIntake = false;
        openTransfer = false;
        panelsTelemetry.setUpdateInterval(100);
        telemetry.setMsTransmissionInterval(100);
        panelsTelemetry.addLine("Ready - press START");
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void start() {
        alliance = blueAlliance ? Alliance.BLUE : Alliance.RED;
        Pose redStart = new Pose(redStartX, redStartY, Math.toRadians(redStartHeadingDegrees));
        robot.initialize(hardwareMap, null, null, TwoTipRoutes.transformPose(redStart, alliance));
        runIntake = false;
        openTransfer = false;
        wasTransferOpen = false;
        lastTelemetryNanos = 0;
        started = true;
    }

    @Override
    public void periodic() {
        if (!started) return;
        robot.shooter.setVelocityConstants(kP, kS, kV);
        robot.shooter.setBangBang(bangBangEnabled, bangBangThresholdRPM, bangBangPower);
        robot.transfer.setRollerVelocityConstants(rollerKP, rollerKI, rollerKD, rollerKV);
        robot.transfer.setRollerVelocity(rollerTargetVelocity);

        if (openTransfer && !wasTransferOpen) {
            runIntake = true;
            robot.intake.restart();
        }
        wasTransferOpen = openTransfer;
        robot.intake.setPower(runIntake ? 1 : 0);
        robot.transfer.setFeeding(openTransfer);
        robot.shooter.setVelocity(targetVelocity);
        long now = System.nanoTime();
        if (lastTelemetryNanos != 0 && now - lastTelemetryNanos < 100_000_000L) return;
        lastTelemetryNanos = now;
        Pose pose = robot.pedro.follower().pose();
        HiveTarget hive = alliance.targetForY(pose.y(), TurretConfig.halfwayY);
        double distance = hive == null ? Double.NaN : Math.hypot(hive.x - pose.x(), hive.y - pose.y());
        panelsTelemetry.addData("Hive", hive == null ? "--" : hive.name());
        panelsTelemetry.addData("Hive distance (in)", Double.isFinite(distance) ? distance : "--");
        panelsTelemetry.addData("Target Velocity (RPM)", robot.shooter.isEnabled()
                ? robot.shooter.getTargetVelocity() : 0.0);
        panelsTelemetry.addData("Flywheel Velocity (RPM)", robot.shooter.getFlywheelVelocity());
        panelsTelemetry.addData("Roller Target Velocity (RPM)", robot.transfer.getTargetVelocity());
        panelsTelemetry.addData("Roller Velocity (RPM)", robot.transfer.getRollerVelocity());
        panelsTelemetry.addData("Flywheel Power", robot.shooter.getFlywheelPower());
        panelsTelemetry.addData("Flywheel Mode", robot.shooter.isBangBangActive() ? "BB" : "PSV");
        panelsTelemetry.addData("Roller Power", robot.transfer.getRollerPower());
        panelsTelemetry.addData("Transfer", robot.transfer.getStatus());
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void end() {
        started = false;
        runIntake = false;
        openTransfer = false;
        robot.stopImmediately();
        panelsTelemetry.addLine("Stopped");
        panelsTelemetry.update(telemetry);
    }
}
