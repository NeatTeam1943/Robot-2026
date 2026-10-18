// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Swerve;

import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.SwerveSimulationConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Utils.Simulation.FieldObstacles;
import frc.robot.Utils.Simulation.TalonMotorSimulation;

/**
 * Drivetrain-only simulation, owned and updated by the Swerve subsystem.
 *
 * <p>
 * Each cycle it:
 * <ol>
 * <li>reads the voltage the four drive and steering TalonFXs want to apply,</li>
 * <li>runs the steering motors and the chassis physics (many small
 * steps),</li>
 * <li>writes the results back into the simulated TalonFX, CANcoder and Pigeon
 * sensors,</li>
 * <li>publishes the "actual" robot pose and debug values to the dashboard.</li>
 * </ol>
 * The robot's pose estimator never sees the actual pose directly, so any
 * difference between the two shows up as odometry error.
 */
public final class SwerveSimulation {

    private static final int kModuleCount = 4;

    /* Hardware being simulated */
    private final SwerveModule[] mModules;
    private final Pigeon2 mGyro;
    private final Supplier<Pose2d> mEstimatedPoseSupplier; // the robot's own pose estimate

    /* Physics */
    private final SwervePhysics mChassisPhysics = new SwervePhysics();
    private final TalonMotorSimulation[] mSteeringSimulations = new TalonMotorSimulation[kModuleCount];
    private final TalonFXSimState[] mDriveSimStates = new TalonFXSimState[kModuleCount];
    private final double[] mDriveVoltages = new double[kModuleCount]; // volts, read each cycle
    private final double[] mSteeringAngles = new double[kModuleCount]; // radians, fed to chassis physics
    private double mGyroOffsetRadians; // keeps raw gyro yaw continuous across pose resets
    private boolean mWasEnabled;

    /* Telemetry */
    private final StructPublisher<Pose2d> mActualPosePublisher = NetworkTableInstance.getDefault()
            .getStructTopic(SimulationKeyConstants.kActualPoseKey, Pose2d.struct).publish();

    public SwerveSimulation(SwerveModule[] modules, Pigeon2 gyro,
            Supplier<Pose2d> estimatedPoseSupplier) {
        mModules = modules;
        mGyro = gyro;
        mEstimatedPoseSupplier = estimatedPoseSupplier;
        // Walls, field elements and bump ramps.
        mChassisPhysics.setObstacles(FieldObstacles.createField());
        initializeModules();
        updateSensors();
        displayDashboard();
    }

    /** Sets up the simulated drive and steering motors of every module. */
    private void initializeModules() {
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            SwerveModule module = mModules[moduleIndex];

            // The drive motor's speed comes from the chassis physics, so only its sim
            // state is needed.
            mDriveSimStates[moduleIndex] = module.getDriveMotor().getSimState();
            // Fixed mechanical orientations for this robot's chosen MK4n modules.
            mDriveSimStates[moduleIndex].Orientation = ChassisReference.CounterClockwise_Positive;

            // The steering motor is a plain geared motor with no hard stops.
            mSteeringSimulations[moduleIndex] = new TalonMotorSimulation(module.getAngleMotor(),
                    DCMotor.getFalcon500(1), SwerveConstants.kAngleGearRatio,
                    SwerveSimulationConstants.kSteeringInertia,
                    SwerveSimulationConstants.kSteeringCurrentLimitAmps,
                    SimulationConstants.kUnboundedMinimum, SimulationConstants.kUnboundedMaximum,
                    ChassisReference.Clockwise_Positive);

            // Start with every wheel pointing forward.
            module.writeSimCANcoder(0, 0);
            module.getAngleMotor().setPosition(0);
        }
    }

    /** For the Swerve subsystem's simulationPeriodic method. */
    public void update() {
        readMotorOutputs();
        updatePhysics();
        updateSensors();
        displayDashboard();
    }

    /** Reads the voltage every motor controller wants to apply this cycle. */
    private void readMotorOutputs() {
        double batteryVoltage = RobotController.getBatteryVoltage();
        // Follow the real drive motors' brake/coast setting; it is re-read when the robot is enabled.
        if (DriverStation.isEnabled() && !mWasEnabled) {
            mChassisPhysics.setDriveCoast(TalonMotorSimulation.isCoast(mModules[0].getDriveMotor()));
        }
        mWasEnabled = DriverStation.isEnabled();
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            TalonFXSimState driveSimState = mDriveSimStates[moduleIndex];
            driveSimState.setSupplyVoltage(batteryVoltage);
            // A disabled robot applies no voltage.
            mDriveVoltages[moduleIndex] = DriverStation.isEnabled() ? driveSimState.getMotorVoltage() : 0;
            mSteeringSimulations[moduleIndex].readOutput();
        }
    }

    /** Runs the steering motors and the chassis in many small time steps. */
    private void updatePhysics() {
        for (int step = 0; step < SimulationConstants.kSubstepCount; step++) {
            for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
                TalonMotorSimulation steeringSimulation = mSteeringSimulations[moduleIndex];
                steeringSimulation.updatePhysics(SimulationConstants.kSubstepPeriodSeconds);
                mSteeringAngles[moduleIndex] = steeringSimulation.getPositionRadians();
            }
            // The chassis moves according to the wheels' current voltage and direction.
            mChassisPhysics.update(mDriveVoltages, mSteeringAngles,
                    SimulationConstants.kSubstepPeriodSeconds);
        }
    }

    /** Writes the simulated results back into the sensors robot code reads. */
    private void updateSensors() {
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            TalonMotorSimulation steeringSimulation = mSteeringSimulations[moduleIndex];
            steeringSimulation.writeSensors();

            // Wheel position/velocity -> drive motor rotor values (through the gearbox).
            mDriveSimStates[moduleIndex].setRawRotorPosition(
                    mChassisPhysics.getWheelPositionRotations(moduleIndex) * SwerveConstants.kDriveGearRatio);
            mDriveSimStates[moduleIndex].setRotorVelocity(
                    mChassisPhysics.getWheelVelocityRps(moduleIndex) * SwerveConstants.kDriveGearRatio);

            // The CANcoder reads the wheel's steering angle directly.
            mModules[moduleIndex].writeSimCANcoder(steeringSimulation.getPositionRadians() / (2 * Math.PI),
                    steeringSimulation.getVelocityRadiansPerSecond() / (2 * Math.PI));
        }

        // Gyro: yaw and yaw rate come from the chassis physics.
        mGyro.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
        mGyro.getSimState().setRawYaw(Math.toDegrees(mChassisPhysics.getYawRadians() + mGyroOffsetRadians));
        mGyro.getSimState().setAngularVelocityZ(
                Math.toDegrees(mChassisPhysics.getAngularVelocityRadiansPerSecond()));
    }

    /** Publishes the actual pose and debug values for the dashboard. */
    private void displayDashboard() {
        mActualPosePublisher.set(mChassisPhysics.getPose());
        SmartDashboard.putNumber(SimulationKeyConstants.kSpeedMetersPerSecondKey,
                mChassisPhysics.getSpeedMetersPerSecond());
        // Distance between where the robot really is and where it thinks it is.
        SmartDashboard.putNumber(SimulationKeyConstants.kOdometryErrorMetersKey,
                mChassisPhysics.getPose().getTranslation()
                        .getDistance(mEstimatedPoseSupplier.get().getTranslation()));
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            SmartDashboard.putNumber(SimulationKeyConstants.kModuleKey + moduleIndex + "SlipMetersPerSecond",
                    mChassisPhysics.getWheelSlipMetersPerSecond(moduleIndex));
            SmartDashboard.putNumber(SimulationKeyConstants.kModuleKey + moduleIndex + "DriveVolts",
                    mDriveVoltages[moduleIndex]);
        }
    }

    /**
     * The given pose lifted and tilted to match the bump the chassis is on, for the
     * 3D field view.
     */
    public Pose3d getDisplayPose(Pose2d pose) {
        return new Pose3d(pose.getX(), pose.getY(), mChassisPhysics.getHeightMeters(),
                new Rotation3d(mChassisPhysics.getRollRadians(), mChassisPhysics.getPitchRadians(),
                        pose.getRotation().getRadians()));
    }

    /** The simulated chassis, for things that interact with it (e.g. fuel). */
    public SwervePhysics getChassisPhysics() {
        return mChassisPhysics;
    }

    /** Teleports the simulated chassis, e.g. to a PathPlanner starting pose. */
    public void resetPose(Pose2d pose) {
        // Keep raw gyro yaw continuous while the pose estimator changes field frames.
        mGyroOffsetRadians += mChassisPhysics.getYawRadians() - pose.getRotation().getRadians();
        mChassisPhysics.resetPose(pose);
    }

    /** Total battery current drawn by the drivetrain, in amps. */
    public double getSupplyCurrentAmps() {
        double totalCurrent = mChassisPhysics.getSupplyCurrentAmps();
        for (TalonMotorSimulation steeringSimulation : mSteeringSimulations) {
            totalCurrent += steeringSimulation.getSupplyCurrentAmps();
        }
        return totalCurrent;
    }
}
