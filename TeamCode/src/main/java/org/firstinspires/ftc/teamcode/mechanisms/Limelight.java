package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import java.util.List;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.TurretConfig;

import dev.nextftc.hardware.webcams.NextLimelight;
import dev.nextftc.robot.Mechanism;

public class Limelight implements Mechanism {
    public enum HiveView { VISIBLE, NO_TAGS, UNKNOWN }
    private final NextLimelight limelight = new NextLimelight("limelight");
    private int pipeline = -1;

    public void initialize() {
        pipeline = -1;
        try {
            limelight.setPollRate(50);
            limelight.start();
        } catch (Exception ignored) {
        }
    }

    public void setPipeline(int index) {
        if (index == pipeline) return;
        try {
            if (limelight.setPipeline(index)) {
                pipeline = index;
            }
        } catch (Exception ignored) {
        }
    }

    public LLResult getLatestResult() {
        try {
            return limelight.getLatestResult();
        } catch (Exception e) {
            return null;
        }
    }

    static boolean isCurrentTagFrame(LLResult frame, double maxAgeMs) {
        if (frame == null || frame.getPipelineIndex() != TurretConfig.pipeline) return false;
        double ageMs = frame.getStaleness() + frame.getCaptureLatency() + frame.getTargetingLatency();
        return ageMs >= 0 && ageMs <= maxAgeMs;
    }

    static HiveView getHiveView(LLResult frame, HiveTarget hive, double alignedForMs) {
        if (!isCurrentTagFrame(frame, Math.min(alignedForMs, TurretConfig.maxFrameAgeMs))) return HiveView.UNKNOWN;
        List<FiducialResult> tags = frame.getFiducialResults();
        if (tags == null) return HiveView.UNKNOWN;
        if (tags.isEmpty()) return HiveView.NO_TAGS;
        if (frame.isValid()) {
            for (FiducialResult tag : tags) {
                if (hive.acceptsTag(tag.getFiducialId())) return HiveView.VISIBLE;
            }
        }
        return HiveView.UNKNOWN;
    }
}
