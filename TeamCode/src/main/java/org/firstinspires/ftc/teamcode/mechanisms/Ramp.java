package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.Range;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;

@Configurable
public class Ramp implements Mechanism {
    private static final double POSITION_STEP = 0.02;
    public static double ramp1UpPosition = 0.4;
    public static double ramp1DownPosition = 0.96;
    public static double ramp2UpPosition = 0.6;
    public static double ramp2DownPosition = 0.04;
    private final NextServo ramp1 = new NextServo("ramp1");
    private final NextServo ramp2 = new NextServo("ramp2");
    private boolean raised;
    private double upTrim;
    private double downTrim;

    public final Command up = instant(() -> setRaised(true));
    public final Command toggle = instant(() -> setRaised(!raised));
    public final Command stepUp = instant(() -> adjustSelectedPreset(POSITION_STEP));
    public final Command stepDown = instant(() -> adjustSelectedPreset(-POSITION_STEP));

    public void setRaised(boolean raised) {
        this.raised = raised;
        double trim = raised ? upTrim : downTrim;
        ramp1.setPosition((raised ? ramp1UpPosition : ramp1DownPosition) - trim);
        ramp2.setPosition((raised ? ramp2UpPosition : ramp2DownPosition) + trim);
    }

    private void adjustSelectedPreset(double step) {
        double ramp1Base = raised ? ramp1UpPosition : ramp1DownPosition;
        double ramp2Base = raised ? ramp2UpPosition : ramp2DownPosition;
        double trim = Range.clip((raised ? upTrim : downTrim) + step,
                Math.max(ramp1Base - 1, -ramp2Base), Math.min(ramp1Base, 1 - ramp2Base));
        if (raised) upTrim = trim;
        else downTrim = trim;
        setRaised(raised);
    }

    public String getStatus() {
        return raised ? "Up" : "Down";
    }
}
