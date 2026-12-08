package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

@Configurable
public class Shooter implements Mechanism {
    public static final double TICKS_PER_REVOLUTION = 28.0;

    public static double kP = 0.001867;
    public static double kS = 0.0;
    public static double kV = 0.0001587;
    public static double toleranceRPM = 160.0;

    public static double defaultRPM = 3480.0;

    public static boolean bangBangEnabled = false;
    public static double bangBangThresholdRPM = 300.0;
    public static double bangBangPower = 1.0;

    private final NextMotor flywheel = new NextMotor("flywheel", Units.Rotations.of(1.0 / TICKS_PER_REVOLUTION));
    private double targetRPM;
    private boolean bangBangActive;

    public final Command runFlywheel = instant(() -> setVelocity(defaultRPM));
    public final Command stopFlywheel = instant(this::stopImmediately);

    public void initialize() {
        flywheel.setDirection(NextMotor.Direction.REVERSE);
        setVelocityConstants(kP, kS, kV);
        stopImmediately();
    }

    public void setVelocity(double rpm) {
        rpm = Math.max(0, rpm);
        if (rpm == targetRPM) return;
        targetRPM = rpm;
        if (targetRPM == 0) {
            stopImmediately();
        } else {
            flywheel.setVelocitySetpoint(Units.RotationsPerMinute.of(targetRPM));
        }
    }

    @Override
    public void periodic() {
        if (!isEnabled() || !bangBangEnabled) return;
        double error = targetRPM - getFlywheelVelocity();
        if (Math.abs(error) > bangBangThresholdRPM) {
            // Far from target: full power (or coast), then hand back to the velocity PID.
            bangBangActive = true;
            flywheel.setThrottle(error > 0 ? bangBangPower : 0);
        } else if (bangBangActive) {
            bangBangActive = false;
            flywheel.getVelocityPID().reset();
            flywheel.setVelocitySetpoint(Units.RotationsPerMinute.of(targetRPM));
        }
    }

    public void setBangBang(boolean enabled, double thresholdRPM, double power) {
        bangBangEnabled = enabled;
        bangBangThresholdRPM = thresholdRPM;
        bangBangPower = power;
    }

    public boolean isBangBangActive() { return bangBangActive; }

    public void setVelocityConstants(double kP, double kS, double kV) {
        flywheel.getVelocityConstants()
                .withP(kP)
                .withS(kS)
                .withV(kV);
    }

    public double getTargetVelocity() { return targetRPM; }

    public double getFlywheelVelocity() {
        return flywheel.getEncoderVelocity().into(Units.RotationsPerMinute);
    }

    public double getFlywheelPower() { return flywheel.getThrottle(); }
    public boolean isEnabled() { return targetRPM > 0; }

    public boolean isReady() {
        return isEnabled() && Math.abs(getFlywheelVelocity() - targetRPM) <= toleranceRPM;
    }

    public void stopImmediately() {
        targetRPM = 0;
        bangBangActive = false;
        flywheel.getVelocityPID().reset();
        flywheel.setThrottle(0);
    }
}
