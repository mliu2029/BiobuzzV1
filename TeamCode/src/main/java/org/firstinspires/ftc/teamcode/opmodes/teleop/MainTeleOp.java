package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.groups.Groups.parallel;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Hive;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipRoutes;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Calculations;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.SolversScopeLog;
import org.firstinspires.ftc.teamcode.util.OpModeStorage.AutonomousEndState;
import java.util.Locale;

public abstract class MainTeleOp extends NextOpMode {
    private static final int TELEMETRY_INTERVAL_MS = 200;
    private static final int BUTTON_RUMBLE_MS = 150;
    private static final double FIELD_SIZE_INCHES = 144.0;
    private static final double ROBOT_LENGTH_INCHES = 16.0;
    private static final double ROBOT_WIDTH_INCHES = 14.05512;
    protected final Robot robot;
    protected final CommandGamepad driver = new CommandGamepad(gamepad1);
    private final Alliance alliance;
    private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double shooterTrimRPM;

    protected MainTeleOp(Robot robot, Alliance alliance) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.alliance = alliance;
        robot.prepareForInit(hardwareMap);
        // Create Pinpoint in INIT so it calibrates before the saved pose is applied at START.
        robot.drivetrain.stopImmediately();
        panelsTelemetry.setUpdateInterval(TELEMETRY_INTERVAL_MS);
        telemetry.setMsTransmissionInterval(TELEMETRY_INTERVAL_MS);
    }

    private void configureControls() {
        CommandGamepad driver2 = new CommandGamepad(gamepad2);

        driver.triangle().onTrue(robot.ramp.toggle);

        driver.circle().onTrue(robot.intake.runIntake);
        driver.square().onTrue(robot.intake.reverseIntake);
        driver.cross().onTrue(robot.intake.stopIntake);

        driver.dpadUp().onTrue(robot.shooter.instant(this::updateShooterVelocity));
        driver.dpadDown().onTrue(robot.shooter.stopFlywheel);
        driver.dpadRight().onTrue(adjustShooterRPM(50));
        driver.dpadLeft().onTrue(adjustShooterRPM(-50));

        driver.rightBumper().onTrue(parallel(robot.intake.runIntake, robot.transfer.feed));
        driver.rightBumper().onFalse(robot.transfer.stopFeeding);

        driver2.triangle().onTrue(Commands.instant(robot.drivetrain::toggleFieldCentric));
        driver2.circle().onTrue(robot.ramp.stepUp);
        driver2.cross().onTrue(robot.ramp.stepDown);
        driver2.square().onTrue(robot.turret.toggleRecenter);
        driver2.dpadUp().onTrue(Commands.instant(() -> resetPoseAtCorner(false, false)));
        driver2.dpadLeft().onTrue(Commands.instant(() -> resetPoseAtCorner(false, true)));
        driver2.dpadRight().onTrue(Commands.instant(() -> resetPoseAtCorner(true, false)));
        driver2.dpadDown().onTrue(Commands.instant(() -> resetPoseAtCorner(true, true)));

        driver2.leftBumper().onTrue(robot.turret.manualLeft);
        driver2.leftBumper().onFalse(robot.turret.manualStop);
        driver2.rightBumper().onTrue(robot.turret.manualRight);
        driver2.rightBumper().onFalse(robot.turret.manualStop);
    }

    // Rumble gamepad 2 on any button press so the operator feels each input register.
    private void rumbleOnDriver2Press() {
        boolean pressed = gamepad2.triangleWasPressed()
                | gamepad2.crossWasPressed() | gamepad2.circleWasPressed() | gamepad2.squareWasPressed()
                | gamepad2.dpadUpWasPressed() | gamepad2.dpadDownWasPressed()
                | gamepad2.dpadLeftWasPressed() | gamepad2.dpadRightWasPressed()
                | gamepad2.leftBumperWasPressed() | gamepad2.rightBumperWasPressed();
        if (pressed) gamepad2.rumble(BUTTON_RUMBLE_MS);
    }

    private Command adjustShooterRPM(double delta) {
        return robot.shooter.instant(() -> {
            shooterTrimRPM += delta;
            updateShooterVelocity();
        });
    }

    private void updateShooterVelocity() {
        robot.shooter.setVelocity(getShooterBaseRPM() + shooterTrimRPM);
    }

    protected double getShooterBaseRPM() {
        return Calculations.teleOpFlywheelRPM(getHiveDistance());
    }

    protected final double getHiveDistance() {
        return robot.turret.getTarget().distanceTo(robot.pedro.follower().pose());
    }

    private void resetPoseAtCorner(boolean farX, boolean farY) {
        boolean blue = alliance == Alliance.BLUE;
        boolean highX = farX ^ blue;
        boolean highY = farY ^ blue;
        double x = highX ? FIELD_SIZE_INCHES - ROBOT_WIDTH_INCHES / 2 : ROBOT_WIDTH_INCHES / 2;
        double y = highY ? FIELD_SIZE_INCHES - ROBOT_LENGTH_INCHES / 2 : ROBOT_LENGTH_INCHES / 2;
        robot.pedro.follower().setPose(new Pose(x, y, Math.toRadians(highY ? 270.0 : 90.0)));
        robot.turret.resetAimTracking();
    }

    protected void addAdditionalDriverTelemetry() { }

    @Override
    public void disabledPeriodic() {
        AutonomousEndState handoff = OpModeStorage.getAutonomousEndState(alliance);
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Auto pose", handoff == null ? "None saved" : handoff.pose);
        telemetry.update();
    }

    @Override
    public void start() {
        AutonomousEndState handoff = OpModeStorage.consumeAutonomousEndState(alliance);
        if (handoff != null) {
            robot.initialize(hardwareMap, alliance, handoff.turretZeroTicks, handoff.pose);
        } else {
            robot.initialize(hardwareMap, alliance, null, TwoTipRoutes.startPose(Hive.CLOSE, alliance));
        }
        shooterTrimRPM = 0;
        gamepad2.resetEdgeDetection();
        robot.drivetrain.setAlliance(alliance);
        configureControls();
        robot.drivetrain.drive(driver).schedule();
        robot.turret.useOdometryAim(robot.pedro.follower()::pose);
        robot.turret.setOdometryVisionEnabled(true);
        loopTimer.reset();
        SolversScopeLog.start(getClass().getSimpleName());
    }

    @Override
    public void periodic() {
        SolversScopeLog.beforeLoop();
        try {
            teleopPeriodic();
        } finally {
            SolversScopeLog.afterLoop(robot, alliance);
        }
    }

    private void teleopPeriodic() {
        rumbleOnDriver2Press();
        if (robot.shooter.isEnabled()) updateShooterVelocity();

        Pose pose = robot.pedro.follower().pose();
        addDriverData("Drive", robot.drivetrain.isFieldCentric() ? "FIELD-CENTRIC" : "Robot-centric");
        addDriverData("Ramp", robot.ramp.getStatus());
        addDriverData("Pose (X / Y / heading)", String.format(Locale.US, "%.1f / %.1f / %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        addDriverData("Turret target", robot.turret.getTarget());
        addDriverData("Turret", robot.turret.getMotionStatus());
        addDriverData("Turret deg (actual / target)", String.format(Locale.US, "%.1f / %.1f",
                robot.turret.getDegrees(), robot.turret.getTargetDegrees()));
        addDriverData("Vision", robot.turret.getVisionStatus());
        addDriverData("Shooter RPM (actual / target)", String.format(Locale.US, "%.0f / %.0f%s",
                robot.shooter.getFlywheelVelocity(), robot.shooter.getTargetVelocity(),
                robot.shooter.isReady() ? " READY" : ""));
        addDriverData("Loop time (ms)", loopTimer.milliseconds());
        loopTimer.reset();
        addAdditionalDriverTelemetry();
        panelsTelemetry.update();
        telemetry.update();
    }

    protected final void addDriverData(String caption, Object value) {
        telemetry.addData(caption, value);
        panelsTelemetry.addData(caption, value);
    }

    @Override
    public void end() {
        try {
            robot.stopImmediately();
        } finally {
            SolversScopeLog.stop();
        }
    }
}
