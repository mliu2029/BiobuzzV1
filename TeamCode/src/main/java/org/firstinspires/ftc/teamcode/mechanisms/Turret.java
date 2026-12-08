package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Calculations;
import org.firstinspires.ftc.teamcode.util.HiveTarget;
import org.firstinspires.ftc.teamcode.util.TurretConfig;

public class Turret implements Mechanism {
    // In AUTO, visionTagId >= 0 means a Limelight correction replaced the odometry setpoint.
    private enum Mode { OFF, MANUAL, AUTO }
    private static final double[] TAG_X_INCHES = {-6.5, -2.75, 2.75, 6.5};

    private DcMotorImplEx turretMotor;
    private final NextMotor turret = new NextMotor("turret", Units.Degrees.of(0), 0);
    private final Limelight limelight;
    private Supplier<Pose> poseSupplier;
    private Alliance alliance;
    private HiveTarget target;
    private HiveTarget requestedTarget;
    private Mode mode = Mode.OFF;
    private boolean visionEnabled;
    private int zeroTicks;
    private double manualDirection;
    private double targetDegrees = Double.NaN;
    private int visionTagId = -1;
    private double visionErrorDegrees = Double.NaN;
    private double visionDegrees = Double.NaN;

    public final Command toggleRecenter = instant(this::toggleManualRecenter);
    public final Command manualLeft = instant(() -> setManualInput(true, false));
    public final Command manualRight = instant(() -> setManualInput(false, true));
    public final Command manualStop = instant(() -> setManualInput(false, false));

    public Turret(Limelight limelight) {
        this.limelight = limelight;
    }

    // savedZeroTicks keeps the encoder reference from Auto; pass null to zero at the current position.
    public void initialize(HardwareMap hardwareMap, Alliance alliance, Integer savedZeroTicks) {
        this.alliance = alliance;
        target = alliance.close;
        requestedTarget = null;
        poseSupplier = null;
        visionEnabled = false;
        turretMotor = hardwareMap.get(DcMotorImplEx.class, "turret");
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.clearBulkCache();
        zeroTicks = savedZeroTicks != null ? savedZeroTicks : turretMotor.getCurrentPosition();
        turret.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        limelight.initialize();
        limelight.setPipeline(TurretConfig.pipeline);
        stopImmediately();
    }

    public void useOdometryAim(Supplier<Pose> pose) {
        useOdometryAim(pose, null);
    }

    // hive == null picks the close or far hive from the robot's Y position.
    public void useOdometryAim(Supplier<Pose> pose, HiveTarget hive) {
        poseSupplier = pose;
        requestedTarget = hive;
        if (hive != null) target = hive;
        resumeAutoAim();
    }

    public void setOdometryVisionEnabled(boolean enabled) {
        if (visionEnabled == enabled) return;
        visionEnabled = enabled;
        resetAimTracking();
    }

    private void resumeAutoAim() {
        // Leaving manual mode re-zeros the turret where the driver left it.
        if (mode == Mode.MANUAL) zeroTicks = getEncoderTicks();
        manualDirection = 0;
        mode = Mode.AUTO;
        resetAimTracking();
    }

    public void toggleManualRecenter() {
        if (mode == Mode.MANUAL) {
            resumeAutoAim();
        } else {
            stopImmediately();
            mode = Mode.MANUAL;
        }
    }

    public void setManualInput(boolean left, boolean right) {
        manualDirection = mode == Mode.MANUAL && left != right ? (left ? 1 : -1) : 0;
    }

    public void stopImmediately() {
        mode = Mode.OFF;
        manualDirection = 0;
        resetAimTracking();
    }

    public void resetAimTracking() {
        targetDegrees = Double.NaN;
        visionTagId = -1;
        visionDegrees = Double.NaN;
        visionErrorDegrees = Double.NaN;
        turret.getPositionPID().reset();
        turret.setThrottle(0);
    }

    @Override
    public void periodic() {
        if (mode == Mode.OFF) return;
        double current = getDegrees();

        if (mode == Mode.MANUAL) {
            boolean atLimit = manualDirection < 0 ? current <= TurretConfig.minDegrees
                    : manualDirection > 0 && current >= TurretConfig.maxDegrees;
            setPower(atLimit ? 0 : manualDirection * TurretConfig.manualPower);
            return;
        }

        Pose pose = poseSupplier.get();
        HiveTarget selected = requestedTarget != null ? requestedTarget
                : alliance.targetForY(pose.y(), TurretConfig.halfwayY);
        if (selected != target) {
            target = selected;
            visionDegrees = Double.NaN;
            turret.getPositionPID().reset();
        }

        visionTagId = -1;
        visionErrorDegrees = Double.NaN;
        targetDegrees = reachable(Calculations.bearing(pose.x(), pose.y(), pose.heading(), target), current);
        if (visionEnabled && !Double.isNaN(targetDegrees)) updateVision(pose, current);
        if (visionTagId < 0) visionDegrees = Double.NaN;

        // The hive is outside the turret's travel.
        if (Double.isNaN(targetDegrees)) {
            turret.getPositionPID().reset();
            turret.setThrottle(0);
            return;
        }

        turret.getPositionConstants()
                .withP(TurretConfig.p)
                .withI(TurretConfig.i)
                .withD(TurretConfig.d);
        double error = targetDegrees - current;
        double staticPower = Math.signum(error) * TurretConfig.staticPower
                * Math.min(1, Math.abs(error) / TurretConfig.staticPowerRampDegrees);
        double pidPower = turret.getPositionPID().calculateFromReference(targetDegrees, current);
        setPower(pidPower + staticPower);
    }

    private void setPower(double power) {
        turret.setThrottle(Range.clip(power, -TurretConfig.maxPower, TurretConfig.maxPower));
    }

    // Replaces the odometry setpoint with a Limelight correction when a hive tag is close to center.
    private void updateVision(Pose pose, double current) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;
        double distance = target.distanceTo(pose);
        for (FiducialResult tag : result.getFiducialResults()) {
            if (!target.acceptsTag(tag.getFiducialId())) continue;
            double tagX = TAG_X_INCHES[tag.getFiducialId() - target.firstTagId];
            double error = tag.getTargetXDegrees()
                    + Math.toDegrees(Math.atan2(-tagX, distance)) + TurretConfig.visionOffsetDegrees;
            if (Math.abs(error) >= TurretConfig.acquireDegrees) continue;
            double requested = Math.abs(error) > TurretConfig.toleranceDegrees
                    ? current + TurretConfig.txToCcwSign * error
                    : Double.isNaN(visionDegrees) ? current : visionDegrees;
            double setpoint = reachable(requested, current);
            if (Double.isNaN(setpoint)) continue;
            visionTagId = tag.getFiducialId();
            visionErrorDegrees = error;
            visionDegrees = targetDegrees = setpoint;
            return;
        }
    }

    private double reachable(double degrees, double current) {
        return Calculations.reachableAngle(degrees, current, TurretConfig.minDegrees, TurretConfig.maxDegrees);
    }

    public double getDegrees() {
        return (getEncoderTicks() - zeroTicks) * TurretConfig.getDegreesPerEncoderTick();
    }

    public int getEncoderZeroTicks() { return zeroTicks; }

    public int getEncoderTicks() {
        return turretMotor == null ? 0 : turretMotor.getCurrentPosition();
    }

    public double getPidErrorDegrees() { return targetDegrees - getDegrees(); }

    public boolean isAligned() {
        return mode == Mode.AUTO
                && Math.abs(targetDegrees - getDegrees()) <= TurretConfig.toleranceDegrees
                && (visionTagId < 0 || isVisionAligned());
    }

    public boolean isVisionAligned() {
        return visionTagId >= 0 && Math.abs(visionErrorDegrees) <= TurretConfig.toleranceDegrees;
    }

    // True when odometry says the turret is pointed within toleranceDegrees of the hive, so a
    // missing tag means the hive is gone rather than out of view.
    public boolean isWithinOdometryAim(double toleranceDegrees) {
        return mode == Mode.AUTO && visionTagId < 0
                && Math.abs(Calculations.normalize(getPidErrorDegrees())) <= toleranceDegrees;
    }

    public boolean hasCurrentHiveTag() {
        return limelight.seesHive(target);
    }

    public HiveTarget getTarget() { return target; }
    public double getTargetDegrees() { return targetDegrees; }
    public double getPower() { return turret.getThrottle(); }
    public String getMotionStatus() {
        if (mode == Mode.OFF) return "Auto aim off";
        if (mode == Mode.MANUAL) return manualDirection == 0 ? "Manual: stopped" : "Manual bumper control";
        if (Double.isNaN(targetDegrees)) return "Selected hive outside turret travel";
        return isAligned() ? "Aligned; PID holding" : "Aiming";
    }
    public String getVisionStatus() {
        if (mode == Mode.OFF) return "Auto aim off";
        if (mode == Mode.MANUAL) return "Manual recenter";
        if (!visionEnabled) return "Vision disabled";
        return visionTagId >= 0 ? "Limelight correction: tag " + visionTagId : "Odometry aim";
    }
    public int getVisionTagId() { return visionTagId; }
}
