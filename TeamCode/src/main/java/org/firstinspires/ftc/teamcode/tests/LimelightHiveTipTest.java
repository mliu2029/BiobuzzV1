package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.util.HiveTipDetector;
import org.firstinspires.ftc.teamcode.util.TurretConfig;

// Keep the robot still with the tag in view. Cross/A (re)arms; 200 ms without the tag reports a tip.
@Configurable
@TeleOp(name = "tip detection test", group = "Tuning")
public class LimelightHiveTipTest extends OpMode {
    public static int tagId = 35;

    private Limelight3A camera;
    private HiveTipDetector detector;

    @Override
    public void init() {
        camera = hardwareMap.get(Limelight3A.class, "limelight");
        camera.setPollRateHz(50);
        camera.pipelineSwitch(TurretConfig.pipeline);
        camera.start();
    }

    @Override
    public void loop() {
        if (gamepad1.crossWasPressed()) detector = new HiveTipDetector(tagId);
        if (detector != null) detector.update(camera.getLatestResult(), System.nanoTime());
        telemetry.addData("State", detector == null ? "Press Cross/A to arm" : detector.state());
        telemetry.addData("Tag", tagId);
        telemetry.update();
    }

    @Override
    public void stop() {
        camera.stop();
    }
}
