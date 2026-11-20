package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

public class Intake implements Mechanism {
    private final NextMotor intake;
    private boolean enabled;

    public final Command runIntake = instant(() -> setPower(1.0));
    public final Command runIntakeReverse = instant(() -> setPower(-1.0));
    public final Command stopIntake = instant(this::stopImmediately);

    public Intake() {
        this(new NextMotor("intake"));
    }

    Intake(NextMotor intake) {
        this.intake = intake;
    }

    public void initialize() {
        intake.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);
        intake.setDirection(NextMotor.Direction.FORWARD);
        stopImmediately();
    }

    public void setPower(double power) {
        intake.setThrottle(power);
    }

    public double getVelocity() { return -intake.getEncoderVelocity().into(Units.RadiansPerSecond); }
    public double getPower() { return Math.max(-1, Math.min(1, intake.getThrottle())); }
    public boolean isEnabled() { return enabled; }

    public void stopImmediately() {
        setPower(0.0);
    }
}
