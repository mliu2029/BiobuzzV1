package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

@Configurable
public class Transfer implements Mechanism {
    public static final double ticksPerRevolution = 28.0;

    public static double openPosition = 0.5;
    public static double blockedPosition = 0.25;

    public static double kP = 0.000002;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kV = 0.000204;
    public static double rollerDefaultRPM = 1925;

    private final NextServo transfer = new NextServo("transfer");
    private final NextMotor roller = new NextMotor("rollers", Units.Rotations.of(1.0 / ticksPerRevolution));
    private boolean feeding;
    private double rollerTarget = rollerDefaultRPM;

    public final Command feed = instant(() -> setFeeding(true));
    public final Command stopFeeding = instant(() -> setFeeding(false));

    public void initialize() {
        transfer.enable();
        roller.setDirection(NextMotor.Direction.FORWARD);
        setRollerVelocityConstants(kP, kI, kD, kV);
        rollerTarget = rollerDefaultRPM;
        setFeeding(false);
    }

    // Opens the gate and spins the rollers while feeding; closes and stops them otherwise.
    public void setFeeding(boolean feeding) {
        this.feeding = feeding;
        transfer.setPosition(feeding ? openPosition : blockedPosition);
        if (feeding && rollerTarget > 0) {
            roller.setVelocitySetpoint(Units.RotationsPerMinute.of(rollerTarget));
        } else {
            roller.getVelocityPID().reset();
            roller.setThrottle(0);
        }
    }

    public void setRollerVelocity(double rpm) {
        rollerTarget = Math.max(0, rpm);
    }

    public void setRollerVelocityConstants(double kP, double kI, double kD, double kV) {
        roller.getVelocityConstants().withP(kP).withI(kI).withD(kD).withV(kV);
    }

    public double getTargetVelocity() { return feeding ? rollerTarget : 0; }

    public double getRollerVelocity() {
        return roller.getEncoderVelocity().into(Units.RotationsPerMinute);
    }

    public double getRollerPower() { return roller.getThrottle(); }

    public String getStatus() { return feeding ? "Feeding" : "Closed"; }

    public void stopImmediately() {
        setFeeding(false);
    }
}
