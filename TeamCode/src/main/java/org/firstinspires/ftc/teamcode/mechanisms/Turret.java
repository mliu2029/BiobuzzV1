package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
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
    private enum Mode { OFF, MANUAL, LIMELIGHT, ODOMETRY }
    // Horizontal tag positions relative to the cell center, in tag-ID order (inches).
    private static final double[] TAG_X_INCHES = {-6.5, -2.75, 2.75, 6.5};

    private DcMotorImplEx turretMotor;
    // A lower live power cap must take effect even if the change is small.
    private final NextMotor turret = new NextMotor("turret", Units.Degrees.of(0), 0);
    private final Limelight limelight;
    private Supplier<Pose> poseSupplier;
    private Alliance alliance;
    private HiveTarget target;
    private HiveTarget requestedTarget;
    private Mode mode = Mode.OFF;
    private boolean initialized;
    private boolean visionEnabled;
    private double startingDegrees;
    private int zeroTicks;
    private double degreesPerEncoderTick = Double.NaN;
    private double manualDirection;
    private double targetDegrees = Double.NaN;
    private int recenterCount;

    private int visionTagId = -1;
    private double visionErrorDegrees = Double.NaN;
    private double visionFrameAgeMs = Double.NaN;
    private int visionPipeline = -1;
    private String visionStatus = "Vision disabled";
    private String motionStatus = "Auto aim off";
    private double visionDegrees = Double.NaN;
    private LLResult aimFrame;

    public final Command toggleRecenter = instant(this::toggleManualRecenter);
    public final Command manualLeft = instant(() -> setManualInput(true, false));
    public final Command manualRight = instant(() -> setManualInput(false, true));
    public final Command manualStop = instant(() -> setManualInput(false, false));

    public Turret(Limelight limelight) {
        this.limelight = limelight;
    }

    public void initialize(HardwareMap hardwareMap, Alliance alliance) {
        initialize(hardwareMap, alliance, 0);
    }

    public void initialize(HardwareMap hardwareMap, Alliance alliance, double startingDegrees) {
        this.alliance = alliance;
        target = alliance.close;
        requestedTarget = null;
        this.startingDegrees = startingDegrees;
        zeroTicks = 0;
        poseSupplier = null;
        visionEnabled = false;
        recenterCount = 0;
        turretMotor = hardwareMap.get(DcMotorImplEx.class, "turret");
        turretMotor.setPower(0);
        // Relative encoder: the caller establishes the physical starting angle.
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        updateEncoderScale();
        turret.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        initialized = true;
        limelight.initialize();
        stopImmediately();
    }

    public void useOdometryAim(Supplier<Pose> pose) {
        useOdometryAim(pose, null);
    }

    /** A non-null hive keeps autonomous aim on the planner's target across the field. */
    public void useOdometryAim(Supplier<Pose> pose, HiveTarget hive) {
        poseSupplier = pose;
        requestedTarget = hive;
        if (hive != null) target = hive;
        resumeAutoAim();
    }

    public void setOdometryVisionEnabled(boolean enabled) {
        if (visionEnabled == enabled) return;
        visionEnabled = enabled;
        resetAim();
    }

    /** Clear target tracking after a pose/mode change without changing the encoder zero. */
    public void resetAimTracking() {
        resetAim();
    }

    public void resumeAutoAim() {
        if (!initialized) return;
        if (mode == Mode.MANUAL) {
            zeroTicks = getEncoderTicks();
            startingDegrees = 0;
            recenterCount++;
        }
        manualDirection = 0;
        mode = Mode.ODOMETRY;
        resetAim();
    }

    public void toggleManualRecenter() {
        if (!initialized) return;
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
        motionStatus = "Auto aim off";
        resetAim();
        if (initialized) turret.update();
    }

    private void resetAim() {
        targetDegrees = Double.NaN;
        aimFrame = null;
        visionTagId = -1;
        visionDegrees = Double.NaN;
        visionErrorDegrees = Double.NaN;
        turret.getPositionPID().reset();
        turret.setThrottle(0);
    }

    @Override
    public void periodic() {
        if (!initialized) return;
        updateEncoderScale();
        if (!TurretConfig.isEncoderConfigured()) {
            resetAim();
            motionStatus = "Turret disabled: configure encoder ratio and direction";
            turret.update();
            return;
        }
        if (mode == Mode.OFF) return;
        double current = getDegrees();
        if (mode == Mode.MANUAL) {
            double direction = manualDirection;
            if ((current <= TurretConfig.minDegrees && direction < 0)
                    || (current >= TurretConfig.maxDegrees && direction > 0)) direction = 0;
            setLimitedPower(direction * TurretConfig.manualPower);
            motionStatus = direction == 0 ? "Manual: stopped" : "Manual bumper control";
            return;
        }

        visionTagId = -1;
        visionErrorDegrees = Double.NaN;
        aimFrame = null;
        visionFrameAgeMs = Double.NaN;
        visionPipeline = -1;
        visionStatus = "Vision disabled";
        Pose pose = poseSupplier == null ? null : poseSupplier.get();
        double odometryDegrees = pose == null ? Double.NaN : selectOdometryBearing(pose);
        targetDegrees = reachable(odometryDegrees, current);
        mode = Mode.ODOMETRY;
        if (pose == null) {
            visionStatus = "Waiting for odometry pose";
        } else if (visionEnabled && Double.isFinite(targetDegrees)) {
            updateVision(pose, current);
        }
        if (visionTagId < 0) {
            visionDegrees = Double.NaN;
        }
        if (!Double.isFinite(targetDegrees)) {
            turret.setThrottle(0);
            turret.getPositionPID().reset();
            motionStatus = Double.isFinite(odometryDegrees)
                    ? "Selected hive outside turret travel" : "No valid target bearing";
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
        setLimitedPower(pidPower + staticPower);
        motionStatus = isAligned() ? "Aligned; PID holding" : "Aiming";
    }

    private void setLimitedPower(double power) {
        double maxPower = TurretConfig.maxPower;
        if (!Double.isFinite(power) || !Double.isFinite(maxPower)) {
            turret.setThrottle(0);
            return;
        }
        maxPower = Range.clip(maxPower, 0, 1);
        turret.setThrottle(Range.clip(power, -maxPower, maxPower));
    }

    private void updateEncoderScale() {
        double scale = TurretConfig.isEncoderConfigured() ? TurretConfig.getDegreesPerEncoderTick() : 0;
        if (Double.compare(scale, degreesPerEncoderTick) == 0) return;
        degreesPerEncoderTick = scale;
        resetAim();
    }

    private double selectOdometryBearing(Pose pose) {
        HiveTarget selected = requestedTarget != null ? requestedTarget
                : alliance.targetForY(pose.y(), TurretConfig.halfwayY);
        if (selected == null) return Double.NaN;
        if (selected != target) {
            target = selected;
            visionDegrees = Double.NaN;
            turret.getPositionPID().reset();
        }
        return bearing(pose);
    }

    private void updateVision(Pose pose, double current) {
        limelight.setPipeline(TurretConfig.pipeline);
        LLResult result = limelight.getLatestResult();
        aimFrame = result;
        if (result == null || !result.isValid()) {
            visionStatus = "No camera target";
            return;
        }
        visionFrameAgeMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        visionPipeline = result.getPipelineIndex();
        if (!Limelight.isCurrentTagFrame(result, TurretConfig.maxFrameAgeMs)) {
            visionStatus = "Odometry aim; no current hive tag";
            return;
        }
        double distance = Math.hypot(target.x - pose.x(), target.y - pose.y());
        for (FiducialResult tag : result.getFiducialResults()) {
            if (!target.acceptsTag(tag.getFiducialId())) continue;
            double tagX = TAG_X_INCHES[tag.getFiducialId() - target.firstTagId];
            double error = tag.getTargetXDegrees()
                    + Math.toDegrees(Math.atan2(-tagX, distance)) + TurretConfig.visionOffsetDegrees;
            if (!(Math.abs(error) < TurretConfig.acquireDegrees)) continue;
            double requested = Math.abs(error) > TurretConfig.toleranceDegrees
                    ? current + TurretConfig.txToCcwSign * error
                    : Double.isFinite(visionDegrees) ? visionDegrees : current;
            double setpoint = reachable(requested, current);
            if (!Double.isFinite(setpoint)) continue;
            visionTagId = tag.getFiducialId();
            visionErrorDegrees = error;
            visionDegrees = targetDegrees = setpoint;
            mode = Mode.LIMELIGHT;
            visionStatus = "Limelight correction: tag " + visionTagId;
            return;
        }
        visionStatus = "Odometry aim; no usable tag for " + target;
    }

    private double bearing(Pose pose) {
        return Calculations.bearing(pose.x(), pose.y(), pose.heading(), target);
    }

    private double reachable(double degrees, double current) {
        return Calculations.reachableAngle(degrees, current, TurretConfig.minDegrees, TurretConfig.maxDegrees);
    }

    /** Turret angle from REV quadrature counts and the explicit startup/manual zero only. */
    public double getDegrees() {
        return initialized && TurretConfig.isEncoderConfigured()
                ? startingDegrees + (getEncoderTicks() - (double) zeroTicks) * TurretConfig.getDegreesPerEncoderTick()
                : Double.NaN;
    }

    public int getEncoderTicks() {
        return initialized ? turretMotor.getCurrentPosition() : 0;
    }

    public double getPidErrorDegrees() { return targetDegrees - getDegrees(); }

    public String getEncoderConfigurationStatus() {
        return TurretConfig.isEncoderConfigured()
                ? "REV V2 / ratio " + TurretConfig.encoderRevolutionsPerTurretRevolution
                        + " / direction " + TurretConfig.encoderDirection
                : "INVALID ratio/direction: turret output disabled";
    }

    public boolean isAligned() {
        return mode != Mode.OFF && mode != Mode.MANUAL
                && Math.abs(targetDegrees - getDegrees()) <= TurretConfig.toleranceDegrees
                && (mode != Mode.LIMELIGHT || isVisionAligned());
    }

    public boolean isVisionAligned() {
        return visionTagId >= 0 && Math.abs(visionErrorDegrees) <= TurretConfig.toleranceDegrees;
    }

    /** Classify the frame that supplied this cycle's odometry or corrected aim. */
    public Limelight.HiveView getAlignedHiveView(double alignedForMs) {
        if (!isAligned()) return Limelight.HiveView.UNKNOWN;
        return Limelight.getHiveView(aimFrame, target, alignedForMs);
    }

    public HiveTarget getTarget() { return target; }
    public double getTargetDegrees() { return targetDegrees; }
    public double getPower() { return initialized ? Math.max(-1, Math.min(1, turret.getThrottle())) : 0; }
    public String getMode() { return mode.name(); }
    public String getMotionStatus() { return motionStatus; }
    public String getVisionStatus() {
        return mode == Mode.OFF ? "Auto aim off" : mode == Mode.MANUAL ? "Manual recenter" : visionStatus;
    }
    public int getVisionTagId() { return visionTagId; }
    public double getVisionErrorDegrees() { return visionErrorDegrees; }
    public double getVisionFrameAgeMs() { return visionFrameAgeMs; }
    public int getVisionPipeline() { return visionPipeline; }
    public int getRecenterCount() { return recenterCount; }
}
