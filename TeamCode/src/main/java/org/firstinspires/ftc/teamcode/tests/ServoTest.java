package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Ramp;

@Configurable
@TeleOp(name = "ServoTest", group = "Tuning")
public class ServoTest extends OpMode {
    public static double position = 0.5;
    public static double ramp1Position = 0.5;
    public static double ramp2Position = 0.5;
    public static boolean rampUp = true;
    public static boolean runIntake = false;
    public static double intakePower = 1.0;

    private Servo servo;
    private Servo ramp1;
    private Servo ramp2;
    private DcMotorEx intake;
    private boolean wasRampUp;
    private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

    @Override
    public void init() {
        runIntake = false;
        panelsTelemetry.setUpdateInterval(200);
        telemetry.setMsTransmissionInterval(200);
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void start() {
        servo = hardwareMap.get(Servo.class, "transfer");
        ramp1 = hardwareMap.get(Servo.class, "ramp1");
        ramp2 = hardwareMap.get(Servo.class, "ramp2");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        applyRampPreset(rampUp);
        loop();
    }

    @Override
    public void loop() {
        if (rampUp != wasRampUp) applyRampPreset(rampUp);
        servo.setPosition(position);
        ramp1.setPosition(ramp1Position);
        ramp2.setPosition(ramp2Position);
        intake.setPower(runIntake ? intakePower : 0.0);

        panelsTelemetry.addData("Servo Position", servo.getPosition());
        panelsTelemetry.addData("Ramp 1 Position", ramp1.getPosition());
        panelsTelemetry.addData("Ramp 2 Position", ramp2.getPosition());
        panelsTelemetry.addData("Intake Power", intake.getPower());
        panelsTelemetry.addData("Intake Current (A)", intake.getCurrent(CurrentUnit.AMPS));
        panelsTelemetry.update(telemetry);
    }

    private void applyRampPreset(boolean up) {
        ramp1Position = up ? Ramp.ramp1UpPosition : Ramp.ramp1DownPosition;
        ramp2Position = up ? Ramp.ramp2UpPosition : Ramp.ramp2DownPosition;
        wasRampUp = up;
    }

    @Override
    public void stop() {
        runIntake = false;
        intake.setPower(0);
        panelsTelemetry.addLine("Stopped");
        panelsTelemetry.update(telemetry);
    }
}
