package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import dev.nextftc.hardware.RobotController;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.v2.pedro.PedroMechanism;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.mechanisms.Ramp;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Alliance;

public class Robot implements NextRobot {
    public final PedroMechanism pedro = new PedroMechanism(Constants::createFollower);
    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Shooter shooter;
    public final Limelight limelight;
    public final Turret turret;
    public final Transfer transfer;
    public final Ramp ramp;
    private final Set<Mechanism> mechanisms;

    public Robot() {
        RobotController.hardwareEventLoop().clear();
        drivetrain = new Drivetrain(pedro);
        intake = new Intake();
        shooter = new Shooter();
        limelight = new Limelight();
        turret = new Turret(limelight);
        transfer = new Transfer();
        ramp = new Ramp();
        // Update odometry before the turret uses it for aiming.
        mechanisms = Collections.unmodifiableSet(new LinkedHashSet<>(
                List.of(pedro, intake, shooter, transfer, limelight, turret, ramp)));
    }

    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        return mechanisms;
    }

    public void prepareForInit(HardwareMap hardwareMap) {
        Scheduler.reset();
        turret.stopImmediately();
        shooter.prepareForInit();
        intake.stopImmediately();
        transfer.prepareForInit();
        for (DcMotor motor : hardwareMap.getAll(DcMotor.class)) {
            motor.setPower(0);
        }
    }

    public void initialize(HardwareMap hardwareMap) {
        initialize(hardwareMap, null, 0.0, Pose.zero());
    }

    public void initialize(HardwareMap hardwareMap, Alliance alliance, double startingTurretDegrees,
                           Pose startingPose) {
        drivetrain.initialize(startingPose);
        shooter.initialize();
        transfer.initialize();
        intake.initialize();
        ramp.setRaised(true);
        if (alliance != null) {
            turret.initialize(hardwareMap, alliance, startingTurretDegrees);
        } else {
            turret.stopImmediately();
        }
    }

    public void stopImmediately() {
        drivetrain.stopImmediately();
        intake.stopImmediately();
        shooter.stopImmediately();
        transfer.stopImmediately();
        turret.stopImmediately();
    }
}
