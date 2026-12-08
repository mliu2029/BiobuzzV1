package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Intake implements Mechanism {
    private final NextMotor intake = new NextMotor("intake");

    public final Command runIntake = instant(this::restart);
    public final Command reverseIntake = instant(this::reverse);
    public final Command stopIntake = instant(this::stopImmediately);

    public void initialize() {
        intake.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        intake.setDirection(NextMotor.Direction.FORWARD);
        stopImmediately();
    }

    public void restart() {
        setPower(1);
    }

    public void reverse() {
        setPower(-1);
    }

    public void setPower(double power) {
        intake.setThrottle(power);
    }

    public void stopImmediately() {
        setPower(0);
    }
}
