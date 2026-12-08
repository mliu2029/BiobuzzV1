package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import org.firstinspires.ftc.teamcode.util.HiveTarget;

import dev.nextftc.hardware.webcams.NextLimelight;
import dev.nextftc.robot.Mechanism;

public class Limelight implements Mechanism {
    private final NextLimelight limelight = new NextLimelight("limelight");

    public void initialize() {
        limelight.setPollRate(50);
        limelight.start();
    }

    public void setPipeline(int index) {
        limelight.setPipeline(index);
    }

    public LLResult getLatestResult() {
        return limelight.getLatestResult();
    }

    public boolean seesHive(HiveTarget hive) {
        LLResult result = getLatestResult();
        if (result == null) return false;
        for (FiducialResult tag : result.getFiducialResults()) {
            if (hive.acceptsTag(tag.getFiducialId())) return true;
        }
        return false;
    }
}
