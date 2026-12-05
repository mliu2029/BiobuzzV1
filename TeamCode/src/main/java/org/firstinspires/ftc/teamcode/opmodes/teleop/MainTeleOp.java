package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.ivy.groups.Groups.parallel;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.triggers.CommandGamepad;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipPlan.Hive;
import org.firstinspires.ftc.teamcode.opmodes.auto.modular.TwoTipRoutes;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Calculations;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.OpModeStorage.AutonomousEndState;
import org.firstinspires.ftc.teamcode.util.TurretConfig;
import java.util.Locale;

public abstract class MainTeleOp extends NextOpMode {
    private static final int TELEMETRY_INTERVAL_MS = 200;
    private static final int BUTTON_RUMBLE_MS = 150;
    private static final double CORNER_FIELD_SIZE_INCHES = 144.0;
    private static final double ROBOT_LENGTH_INCHES = 16.0;
    private static final double ROBOT_WIDTH_INCHES = 14.05512;
    protected final Robot robot;
    protected final CommandGamepad driver = new CommandGamepad(gamepad1);
    private final Alliance alliance;
    private final TelemetryManager panelsTelemetry =
        PanelsTelemetry.INSTANCE.getTelemetry();
    private long lastTelemetryNanos;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private String poseResetStatus = "Not reset";
    private String startupPoseStatus;
    private String startupTurretStatus;
    private double shooterTrimRPM;
    private boolean fieldCentric;

    protected MainTeleOp(Robot robot, Alliance alliance) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.alliance = alliance;
        robot.prepareForInit(hardwareMap);
        // Initialize and calibrate Pinpoint in INIT, before applying the saved pose at START.
        robot.drivetrain.stopImmediately();
        panelsTelemetry.setUpdateInterval(TELEMETRY_INTERVAL_MS);
        telemetry.setMsTransmissionInterval(TELEMETRY_INTERVAL_MS);
        telemetry.addData("Status", "Initialized");
        telemetry.update();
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

        driver2.cross().onTrue(robot.intake.stopIntake);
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

    private void updateDriver2Buttons() {
        boolean toggleDriveMode = gamepad2.triangleWasPressed();
//        if (toggleDriveMode) fieldCentric = !fieldCentric;

        boolean buttonPressed = toggleDriveMode
                | gamepad2.crossWasPressed() | gamepad2.circleWasPressed() | gamepad2.squareWasPressed()
                | gamepad2.dpadUpWasPressed() | gamepad2.dpadDownWasPressed()
                | gamepad2.dpadLeftWasPressed() | gamepad2.dpadRightWasPressed()
                | gamepad2.leftBumperWasPressed() | gamepad2.rightBumperWasPressed()
                | gamepad2.leftTriggerWasPressed() | gamepad2.rightTriggerWasPressed()
                | gamepad2.leftStickButtonWasPressed() | gamepad2.rightStickButtonWasPressed()
                | gamepad2.shareWasPressed() | gamepad2.optionsWasPressed()
                | gamepad2.psWasPressed() | gamepad2.touchpadWasPressed();
        if (buttonPressed) gamepad2.rumble(BUTTON_RUMBLE_MS);
    }

    private Command adjustShooterRPM(double delta) {
        return robot.shooter.instant(() -> {
            shooterTrimRPM += delta;
            updateShooterVelocity();
        });
    }

    private void updateShooterVelocity() {
        double baseRPM = getShooterBaseRPM();
        robot.shooter.setVelocity(baseRPM > 0 ? baseRPM + shooterTrimRPM : 0);
    }

    protected double getShooterBaseRPM() {
        double distance = getHiveDistance();
        return Double.isFinite(distance) ? Calculations.teleOpFlywheelRPM(distance) : Shooter.defaultRPM;
    }

    protected final double getHiveDistance() {
        Pose pose = robot.pedro.follower().pose();
        HiveTarget hive = robot.turret.getTarget();
        return pose != null && hive != null
                ? Math.hypot(hive.x - pose.x(), hive.y - pose.y()) : Double.NaN;
    }

    private void resetPoseAtCorner(boolean farX, boolean farY) {
        boolean blue = getAlliance() == Alliance.BLUE;
        boolean highX = farX ^ blue;
        boolean highY = farY ^ blue;
        // With the nose pointed away from the Y wall, the robot's length lies along Y.
        double halfWidth = ROBOT_WIDTH_INCHES / 2.0;
        double halfLength = ROBOT_LENGTH_INCHES / 2.0;
        double x = highX ? CORNER_FIELD_SIZE_INCHES - halfWidth : halfWidth;
        double y = highY ? CORNER_FIELD_SIZE_INCHES - halfLength : halfLength;
        double headingDegrees = highY ? 270.0 : 90.0;
        robot.pedro.follower().setPose(new Pose(x, y, Math.toRadians(headingDegrees)));
        robot.turret.resetAimTracking();
        poseResetStatus = String.format(Locale.US, "Reset to (%.1f, %.1f, %.1f deg)",
                x, y, headingDegrees);
    }

    protected Alliance getAlliance() { return alliance; }

    protected void startTurretAim() {
        Follower follower = robot.pedro.follower();
        robot.turret.useOdometryAim(follower::pose);
        robot.turret.setOdometryVisionEnabled(true);
    }

    protected void addAdditionalDriverTelemetry() { }

    @Override
    public void disabledPeriodic() {
        if (!telemetryDue(System.nanoTime())) return;
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Alliance", getAlliance());
        AutonomousEndState handoff = OpModeStorage.getAutonomousEndState(getAlliance());
        if (handoff == null) {
            telemetry.addData("Auto pose", "No matching auto pose saved");
        } else {
            telemetry.addData("Auto pose", "%s | X %.1f / Y %.1f / heading %.1f°",
                    handoffPoseSource(handoff), handoff.pose.x(), handoff.pose.y(),
                    Math.toDegrees(handoff.pose.heading()));
        }
        telemetry.update();
    }

    private static String handoffPoseSource(AutonomousEndState handoff) {
        if (handoff == null) return "Default start";
        return handoff.odometryFault ? "Last valid auto pose (odometry fault)" : "Auto handoff";
    }

    @Override
    public void start() {
        AutonomousEndState handoff = OpModeStorage.getAutonomousEndState(getAlliance());
        Pose startingPose = handoff != null ? handoff.pose : TwoTipRoutes.startPose(Hive.CLOSE, getAlliance());
        Integer turretZeroTicks = OpModeStorage.consumeAutonomousTurretZero(getAlliance());
        telemetry.clearAll();
        robot.initialize(hardwareMap, getAlliance(), turretZeroTicks, startingPose);
        startupTurretStatus = String.format(Locale.US, "%s | %.1f° | zero %d ticks",
                turretZeroTicks != null ? "Auto reference" : "Zeroed at START",
                robot.turret.getDegrees(), robot.turret.getEncoderZeroTicks());
        boolean poseConfirmed = robot.drivetrain.confirmStartingPose(startingPose);
        startupPoseStatus = String.format(Locale.US, "%s | X %.1f / Y %.1f / heading %.1f° | %s",
                handoffPoseSource(handoff),
                startingPose.x(), startingPose.y(), Math.toDegrees(startingPose.heading()),
                poseConfirmed ? "Odometry confirmed" : "Odometry readback did not match");
        if (Thread.currentThread().isInterrupted()) return;
        if (poseConfirmed && handoff != null) OpModeStorage.consumeAutonomousEndState(handoff);
        poseResetStatus = "Not reset";
        shooterTrimRPM = 0;
        robot.transfer.setFeeding(false);
        fieldCentric = false;
        gamepad2.resetEdgeDetection();
        configureControls();
        double driverForwardHeading = getAlliance() == Alliance.RED ? 0.0 : Math.PI;
        robot.drivetrain.drive(driver, () -> fieldCentric, driverForwardHeading).schedule();
        lastTelemetryNanos = 0;
        startTurretAim();
        loopTimer.reset();
    }

    @Override
    public void periodic() {
        double loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();

        updateDriver2Buttons();
        if (robot.shooter.isEnabled()) updateShooterVelocity();
        if (telemetryDue(System.nanoTime())) updateDriverTelemetry(loopTimeMs);
    }

    protected final boolean telemetryDue(long now) {
        if (lastTelemetryNanos != 0
                && now - lastTelemetryNanos < TELEMETRY_INTERVAL_MS * 1_000_000L) return false;
        lastTelemetryNanos = now;
        return true;
    }

    private void updateDriverTelemetry(double loopTimeMs) {
        addDriverData("Drive mode", fieldCentric ? "Field-centric" : "Robot-centric");
        addDriverData("TeleOp start", startupPoseStatus);
        addDriverData("Turret start", startupTurretStatus);
        if (!"Not reset".equals(poseResetStatus)) addDriverData("Pose reset", poseResetStatus);
        Pose pose = robot.pedro.follower().pose();
        addDriverData("Measured pose (X / Y / heading)", String.format(Locale.US, "%.1f / %.3f in / %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        addDriverData("Turret target", String.format(Locale.US, "%s (switch Y %.3f)",
                robot.turret.getTarget(), TurretConfig.halfwayY));
        addDriverData("Turret motion", robot.turret.getMotionStatus());
        addDriverData("Turret deg (actual / target)", String.format(Locale.US, "%.1f / %.1f",
                robot.turret.getDegrees(), robot.turret.getTargetDegrees()));
        addDriverData("Vision", robot.turret.getVisionStatus());
        String shooterState = !robot.shooter.isEnabled() ? "Off"
                : robot.shooter.isReady() ? "Ready" : "Spinning up";
        addDriverData("Shooter (state / actual / target RPM)", String.format(Locale.US, "%s / %.0f / %.0f",
                shooterState, robot.shooter.getFlywheelVelocity(),
                robot.shooter.isEnabled() ? robot.shooter.getTargetVelocity() : 0));
        addDriverData("Loop time (ms)", loopTimeMs);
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
        robot.stopImmediately();
    }
}
