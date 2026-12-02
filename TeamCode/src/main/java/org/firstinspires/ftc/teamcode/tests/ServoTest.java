package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Ramp;

@Configurable
@TeleOp(name = "ServoTest", group = "Tuning")
public class ServoTest extends OpMode {
    public static volatile double position = 0.5;
    public static volatile double ramp1Position = 0.5;
    public static volatile double ramp2Position = 0.5;
    public static volatile boolean rampUp = true;
    public static volatile boolean runIntake = false;
    public static volatile double intakePower = 1.0;

    private Servo servo;
    private Servo ramp1;
    private Servo ramp2;
    private DcMotorEx intake;
    private boolean wasRampUp;
    private long lastTelemetryNanos;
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
        intake.setPower(0);
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        runIntake = false;
        servo.setDirection(Servo.Direction.FORWARD);
        ramp1.setDirection(Servo.Direction.FORWARD);
        ramp2.setDirection(Servo.Direction.FORWARD);
        applyRampPreset(rampUp);
        lastTelemetryNanos = 0;
        loop();
    }

    @Override
    public void loop() {
        if (servo == null || ramp1 == null || ramp2 == null) return;
        boolean up = rampUp;
        if (up != wasRampUp) applyRampPreset(up);
        double requestedPosition = position;
        double ramp1Requested = ramp1Position;
        double ramp2Requested = ramp2Position;
        setPosition(servo, requestedPosition);
        setPosition(ramp1, ramp1Requested);
        setPosition(ramp2, ramp2Requested);
        double requestedIntakePower = intakePower;
        double power = runIntake && Double.isFinite(requestedIntakePower)
                ? Math.max(0.0, Math.min(1.0, requestedIntakePower)) : 0.0;
        long now = System.nanoTime();
        boolean updateTelemetry = lastTelemetryNanos == 0 || now - lastTelemetryNanos >= 200_000_000L;
        double current = Double.NaN;
        if (intake != null) {
            if (power > 0.0 || updateTelemetry) {
                current = intake.getCurrent(CurrentUnit.AMPS);
            }
            if (power > 0.0 && Double.isFinite(current) && current >= Intake.stallCurrentAmps) {
                runIntake = false;
                power = 0.0;
            }
            intake.setPower(power);
        }

        if (!updateTelemetry) return;
        lastTelemetryNanos = now;
        panelsTelemetry.addData("Servo Position", servo.getPosition());
        panelsTelemetry.addData("Ramp 1 Position", ramp1.getPosition());
        panelsTelemetry.addData("Ramp 2 Position", ramp2.getPosition());
        panelsTelemetry.addData("Intake Power", intake == null ? 0 : intake.getPower());
        panelsTelemetry.addData("Intake Current (A)", Double.isFinite(current) ? current : "--");
        panelsTelemetry.update(telemetry);
    }

    private void applyRampPreset(boolean up) {
        ramp1Position = up ? Ramp.ramp1UpPosition : Ramp.ramp1DownPosition;
        ramp2Position = up ? Ramp.ramp2UpPosition : Ramp.ramp2DownPosition;
        wasRampUp = up;
    }

    private static void setPosition(Servo servo, double requestedPosition) {
        if (Double.isFinite(requestedPosition)) {
            servo.setPosition(Math.max(0.0, Math.min(1.0, requestedPosition)));
        }
    }

    @Override
    public void stop() {
        runIntake = false;
        if (intake != null) intake.setPower(0);
        panelsTelemetry.addLine("Stopped");
        panelsTelemetry.update(telemetry);
    }
}
