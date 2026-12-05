package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

public final class OpModeStorage {
    private OpModeStorage() { }

    public static final class AutonomousEndState {
        private final Alliance alliance;
        public final Pose pose;
        public final boolean odometryFault;

        private AutonomousEndState(Alliance alliance, Pose pose, boolean odometryFault) {
            this.alliance = alliance;
            this.pose = pose;
            this.odometryFault = odometryFault;
        }
    }

    private static AutonomousEndState autonomousEndState;
    private static Alliance autonomousTurretAlliance;
    private static int autonomousTurretZeroTicks;

    public static synchronized void saveAutonomousEndState(Alliance alliance, Pose pose) {
        if (pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading())) {
            autonomousEndState = new AutonomousEndState(alliance, pose, false);
        }
    }

    public static synchronized void clearAutonomousEndState() {
        autonomousEndState = null;
        autonomousTurretAlliance = null;
    }

    public static synchronized void markAutonomousOdometryFault() {
        AutonomousEndState state = autonomousEndState;
        if (state != null) {
            autonomousEndState = new AutonomousEndState(state.alliance, state.pose, true);
        }
    }

    public static synchronized AutonomousEndState getAutonomousEndState(Alliance alliance) {
        AutonomousEndState state = autonomousEndState;
        return state != null && state.alliance == alliance ? state : null;
    }

    public static synchronized void consumeAutonomousEndState(AutonomousEndState state) {
        if (autonomousEndState == state) autonomousEndState = null;
    }

    public static synchronized void saveAutonomousTurretZero(Alliance alliance, int zeroTicks) {
        autonomousTurretAlliance = alliance;
        autonomousTurretZeroTicks = zeroTicks;
    }

    public static synchronized Integer consumeAutonomousTurretZero(Alliance alliance) {
        if (alliance == null || autonomousTurretAlliance != alliance) return null;
        autonomousTurretAlliance = null;
        return autonomousTurretZeroTicks;
    }
}
