package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;

import dev.nextftc.robot.opmode.NextTeleop;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.util.Alliance;

@Configurable
@NextTeleop(name = "odo turret test", group = "Tuning")
public class OdoTurretTest extends MainTeleOp {
    public static volatile double shooterVelocity = 0;
    public static volatile boolean autoShooterVelocity = true;
    public static volatile boolean blueAlliance = false;
    public static volatile boolean useVision = true;

    public OdoTurretTest(Robot robot) {
        super(robot, blueAlliance ? Alliance.BLUE : Alliance.RED);
        shooterVelocity = 0;
    }

    @Override
    protected double getShooterBaseRPM() {
        if (autoShooterVelocity) shooterVelocity = super.getShooterBaseRPM();
        return shooterVelocity;
    }

    @Override
    public void periodic() {
        if (autoShooterVelocity && !robot.shooter.isEnabled()) getShooterBaseRPM();
        robot.turret.setOdometryVisionEnabled(useVision);
        super.periodic();
    }

    @Override
    protected void addAdditionalDriverTelemetry() {
        double dist = getHiveDistance();
        addDriverData("Hive dist", Double.isFinite(dist)
                ? String.format(Locale.US, "%.1f in", dist) : "--");
        addDriverData("Vision enabled", useVision);
        addDriverData("Angle source", "REV through-bore encoder; manual/startup zero");
        addDriverData("Turret ticks / power", String.format(Locale.US, "%d / %.3f",
                robot.turret.getEncoderTicks(), robot.turret.getPower()));
        addDriverData("Turret deg (actual / target / PID error)", String.format(Locale.US,
                "%.2f / %.2f / %.2f", robot.turret.getDegrees(),
                robot.turret.getTargetDegrees(), robot.turret.getPidErrorDegrees()));
    }
}
