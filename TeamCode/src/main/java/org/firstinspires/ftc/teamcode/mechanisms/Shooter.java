package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

@Configurable
public class Shooter implements Mechanism {
    public static final double TICKS_PER_REVOLUTION = 28.0;

    public static volatile double kP = 0.001867;
    public static volatile double kS = 0.0;
    public static volatile double kV = 0.0001587;
    public static volatile double toleranceRPM = 160.0;

    public static volatile double defaultRPM = 3480.0;

    // PSV+BB: bang-bang far from the target (full power below, coast above), PSV (kP/kS/kV) near it.
    public static volatile boolean bangBangEnabled = true;
    public static volatile double bangBangThresholdRPM = 300.0;
    public static volatile double bangBangPower = 1.0;

    private final NextMotor flywheel = new NextMotor("flywheel", Units.Rotations.of(1.0 / TICKS_PER_REVOLUTION));
    private boolean enabled;
    private boolean initialized;
    private double targetRPM = defaultRPM;
    private boolean bangBangActive;
    private double appliedSetpointRPM = -1;

    public final Command runFlywheel = instant(() -> setVelocity(targetRPM > 0 ? targetRPM : defaultRPM));
    public final Command stopFlywheel = instant(this::stopImmediately);

    public Command adjustRPM(double delta) {
        return instant(() -> adjustVelocity(delta));
    }

    public void adjustVelocity(double delta) {
        double base = enabled && targetRPM > 0 ? targetRPM : defaultRPM;
        setVelocity(Math.max(0, base + delta));
    }

    public void initialize() {
        targetRPM = defaultRPM;
        stopImmediately();
        flywheel.setDirection(NextMotor.Direction.REVERSE);
        setVelocityConstants(kP, kS, kV);
        initialized = true;
    }

    public void setVelocity(double rpm) {
        double requested = Math.max(0, rpm);
        if (targetRPM == requested && enabled == (requested > 0)) return;
        targetRPM = requested;
        enabled = targetRPM > 0;
        appliedSetpointRPM = -1;
        if (enabled) {
            applyControl();
        } else {
            stopImmediately();
        }
    }

    @Override
    public void periodic() {
        if (initialized && enabled) applyControl();
    }

    private void applyControl() {
        double error = targetRPM - getFlywheelVelocity();
        if (bangBangEnabled) {
            // Hysteresis: leave bang-bang only once inside half the threshold.
            double limit = bangBangActive ? bangBangThresholdRPM * 0.5 : bangBangThresholdRPM;
            if (error > limit) {
                bangBangActive = true;
                appliedSetpointRPM = -1;
                flywheel.setThrottle(bangBangPower);
                return;
            }
            if (error < -limit) {
                bangBangActive = true;
                appliedSetpointRPM = -1;
                flywheel.setThrottle(0);
                return;
            }
        }
        if (bangBangActive || appliedSetpointRPM != targetRPM) {
            if (bangBangActive) flywheel.getVelocityPID().reset();
            bangBangActive = false;
            appliedSetpointRPM = targetRPM;
            flywheel.setVelocitySetpoint(Units.RotationsPerMinute.of(targetRPM));
        }
    }

    public void setBangBang(boolean enabled, double thresholdRPM, double power) {
        bangBangEnabled = enabled;
        bangBangThresholdRPM = Math.max(0, thresholdRPM);
        bangBangPower = Math.max(0, Math.min(1, power));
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
    public boolean isEnabled() { return enabled; }

    public boolean isReady() {
        return enabled && targetRPM > 0
                && Math.abs(getFlywheelVelocity() - targetRPM) <= toleranceRPM;
    }

    public void stopImmediately() {
        enabled = false;
        bangBangActive = false;
        appliedSetpointRPM = -1;
        flywheel.getVelocityPID().reset();
        flywheel.setThrottle(0);
        if (initialized) {
            flywheel.update();
        }
    }

    public void prepareForInit() {
        initialized = false;
        targetRPM = defaultRPM;
        stopImmediately();
    }
}
