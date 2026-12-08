package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import java.util.function.IntPredicate;

// Arms once the hive's tag is seen, then reports a tip once the tag has been gone for LOSS_NANOS.
public final class HiveTipDetector {
    public enum State { WAITING_FOR_TAG, VISIBLE, TAG_LOST }
    private static final long LOSS_NANOS = 200_000_000L;
    private final IntPredicate acceptsTag;
    private long missingSinceNanos = -1;
    private State state = State.WAITING_FOR_TAG;

    public HiveTipDetector(int tagId) {
        this(id -> id == tagId);
    }

    public HiveTipDetector(HiveTarget target) {
        this(target::acceptsTag);
    }

    private HiveTipDetector(IntPredicate acceptsTag) {
        this.acceptsTag = acceptsTag;
    }

    public void update(LLResult result, long now) {
        if (state == State.TAG_LOST) return;
        if (seesTag(result)) {
            state = State.VISIBLE;
            missingSinceNanos = -1;
        } else if (state == State.VISIBLE) {
            if (missingSinceNanos < 0) missingSinceNanos = now;
            else if (now - missingSinceNanos >= LOSS_NANOS) state = State.TAG_LOST;
        }
    }

    private boolean seesTag(LLResult result) {
        if (result == null || !result.isValid()) return false;
        for (FiducialResult tag : result.getFiducialResults()) {
            if (acceptsTag.test(tag.getFiducialId())) return true;
        }
        return false;
    }

    public boolean tipped() { return state == State.TAG_LOST; }
    public State state() { return state; }
}
