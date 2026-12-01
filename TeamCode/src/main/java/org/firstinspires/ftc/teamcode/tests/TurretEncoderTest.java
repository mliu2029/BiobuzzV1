package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "turret encoder test", group = "Tuning")
public class TurretEncoderTest extends OpMode {
    private DcMotorEx turretMotor;

    @Override
    public void init() {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
    }

    @Override
    public void init_loop() {
        loop();
    }

    @Override
    public void loop() {
        telemetry.addData("Turret encoder ticks", turretMotor.getCurrentPosition());
        telemetry.update();
    }
}
