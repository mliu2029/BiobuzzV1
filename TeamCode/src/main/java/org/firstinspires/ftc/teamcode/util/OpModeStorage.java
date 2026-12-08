package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

// Carries the robot pose and turret encoder zero from Auto into TeleOp.
public final class OpModeStorage {
    private OpModeStorage() { }

    public static final class AutonomousEndState {
        public final Alliance alliance;
        public final int turretZeroTicks;
        public volatile Pose pose;

        private AutonomousEndState(Alliance alliance, Pose pose, int turretZeroTicks) {
            this.alliance = alliance;
            this.pose = pose;
            this.turretZeroTicks = turretZeroTicks;
        }
    }

    private static AutonomousEndState autonomousEndState;

    public static void startAutonomous(Alliance alliance, Pose startPose, int turretZeroTicks) {
        autonomousEndState = new AutonomousEndState(alliance, startPose, turretZeroTicks);
    }

    public static void saveAutonomousPose(Pose pose) {
        AutonomousEndState state = autonomousEndState;
        if (state != null) state.pose = pose;
    }

    // Returns the saved state when it belongs to this alliance, or null.
    public static AutonomousEndState getAutonomousEndState(Alliance alliance) {
        AutonomousEndState state = autonomousEndState;
        return state != null && state.alliance == alliance ? state : null;
    }

    // Like getAutonomousEndState, but also clears it so a later TeleOp run starts fresh.
    public static AutonomousEndState consumeAutonomousEndState(Alliance alliance) {
        AutonomousEndState state = getAutonomousEndState(alliance);
        autonomousEndState = null;
        return state;
    }
}
