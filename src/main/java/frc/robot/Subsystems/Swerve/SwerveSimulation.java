// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Swerve;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.SwerveSimulationConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.Utils.Simulation.FieldObstacles;
import frc.robot.Utils.Simulation.mechanisms.SimpleMotorSimulation;

/**
 * Drivetrain-only simulation world, owned and stepped by the Swerve subsystem.
 *
 * <p>
 * Each cycle it:
 * <ol>
 * <li>reads the voltage the four drive and steering TalonFXs want to apply,</li>
 * <li>runs the steering motors (WPILib {@link SimpleMotorSimulation}) and the chassis
 * physics (many small steps),</li>
 * <li>writes the results back into the simulated TalonFX, CANcoder and Pigeon
 * sensors, which the {@link ModuleIO} and {@link GyroIO} then read like real
 * hardware,</li>
 * <li>logs the "actual" robot pose and debug values.</li>
 * </ol>
 * The robot's pose estimator never sees the actual pose directly, so any
 * difference between the two shows up as odometry error.
 */
public final class SwerveSimulation {

    private static final int kModuleCount = 4;

    /* Hardware being simulated */
    private final ModuleIOTalonFX[] mModules;
    private final Pigeon2 mGyro;
    private final Supplier<Pose2d> mEstimatedPoseSupplier; // the robot's own pose estimate

    /* Physics */
    private final SwervePhysics mChassisPhysics = new SwervePhysics();
    private final SimpleMotorSimulation[] mSteeringSimulations = new SimpleMotorSimulation[kModuleCount];
    private final TalonFXSimState[] mDriveSimStates = new TalonFXSimState[kModuleCount];
    private final TalonFXSimState[] mSteeringSimStates = new TalonFXSimState[kModuleCount];
    private final double[] mDriveVoltages = new double[kModuleCount]; // volts, read each cycle
    private final double[] mSteeringVoltages = new double[kModuleCount]; // volts, read each cycle
    private final double[] mSteeringAngles = new double[kModuleCount]; // radians, fed to chassis physics
    private double mGyroOffsetRadians; // keeps raw gyro yaw continuous across pose resets
    private boolean mWasEnabled;

    public SwerveSimulation(ModuleIOTalonFX[] modules, GyroIOPigeon2 gyro,
            Supplier<Pose2d> estimatedPoseSupplier) {
        mModules = modules;
        mGyro = gyro.getPigeon();
        mEstimatedPoseSupplier = estimatedPoseSupplier;
        // Walls, field elements and bump ramps.
        mChassisPhysics.setObstacles(FieldObstacles.createField());
        initializeModules();
        updateSensors();
    }

    /** Sets up the simulated drive and steering motors of every module. */
    private void initializeModules() {
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            ModuleIOTalonFX module = mModules[moduleIndex];

            // The drive motor's speed comes from the chassis physics, so only its sim
            // state is needed.
            mDriveSimStates[moduleIndex] = module.getDriveMotor().getSimState();
            // Fixed mechanical orientations for this robot's chosen MK4n modules.
            mDriveSimStates[moduleIndex].Orientation = ChassisReference.CounterClockwise_Positive;

            // The steering motor is a plain geared motor with no hard stops.
            mSteeringSimStates[moduleIndex] = module.getAngleMotor().getSimState();
            mSteeringSimStates[moduleIndex].Orientation = ChassisReference.Clockwise_Positive;
            mSteeringSimulations[moduleIndex] = new SimpleMotorSimulation(DCMotor.getFalcon500(1),
                    SwerveConstants.kAngleGearRatio, SwerveSimulationConstants.kSteeringInertia);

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
        logOutputs();
    }

    /** Reads the voltage every motor controller wants to apply this cycle. */
    private void readMotorOutputs() {
        double batteryVoltage = RobotController.getBatteryVoltage();
        // Follow the real drive motors' brake/coast setting; it is re-read when the robot is enabled.
        if (DriverStation.isEnabled() && !mWasEnabled) {
            mChassisPhysics.setDriveCoast(NeutralModeUtils.isCoast(mModules[0].getDriveMotor()));
        }
        mWasEnabled = DriverStation.isEnabled();
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            mDriveSimStates[moduleIndex].setSupplyVoltage(batteryVoltage);
            mSteeringSimStates[moduleIndex].setSupplyVoltage(batteryVoltage);
            // A disabled robot applies no voltage.
            mDriveVoltages[moduleIndex] = DriverStation.isEnabled()
                    ? mDriveSimStates[moduleIndex].getMotorVoltage()
                    : 0;
            mSteeringVoltages[moduleIndex] = DriverStation.isEnabled()
                    ? mSteeringSimStates[moduleIndex].getMotorVoltage()
                    : 0;
        }
    }

    /** Runs the steering motors and the chassis in many small time steps. */
    private void updatePhysics() {
        for (int step = 0; step < SimulationConstants.kSubstepCount; step++) {
            for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
                SimpleMotorSimulation steeringSimulation = mSteeringSimulations[moduleIndex];
                steeringSimulation.setInputVoltage(mSteeringVoltages[moduleIndex]);
                steeringSimulation.updateMotor(SimulationConstants.kSubstepPeriodSeconds);
                mSteeringAngles[moduleIndex] = steeringSimulation.getMechanismPosition().getRadians();
            }
            // The chassis moves according to the wheels' current voltage and direction.
            mChassisPhysics.update(mDriveVoltages, mSteeringAngles,
                    SimulationConstants.kSubstepPeriodSeconds);
        }
    }

    /** Writes the simulated results back into the sensors robot code reads. */
    private void updateSensors() {
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            SimpleMotorSimulation steeringSimulation = mSteeringSimulations[moduleIndex];
            double steeringRotations = steeringSimulation.getMechanismPosition().getRadians() / (2 * Math.PI);
            double steeringRps = steeringSimulation.getMechanismVelocityAnglesPerSecond().getRadians() / (2 * Math.PI);

            mSteeringSimStates[moduleIndex].setRawRotorPosition(steeringRotations * SwerveConstants.kAngleGearRatio);
            mSteeringSimStates[moduleIndex].setRotorVelocity(steeringRps * SwerveConstants.kAngleGearRatio);

            // Wheel position/velocity -> drive motor rotor values (through the gearbox).
            mDriveSimStates[moduleIndex].setRawRotorPosition(
                    mChassisPhysics.getWheelPositionRotations(moduleIndex) * SwerveConstants.kDriveGearRatio);
            mDriveSimStates[moduleIndex].setRotorVelocity(
                    mChassisPhysics.getWheelVelocityRps(moduleIndex) * SwerveConstants.kDriveGearRatio);

            // The CANcoder reads the wheel's steering angle directly.
            mModules[moduleIndex].writeSimCANcoder(steeringRotations, steeringRps);
        }

        // Gyro: yaw and yaw rate come from the chassis physics.
        mGyro.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
        mGyro.getSimState().setRawYaw(Math.toDegrees(mChassisPhysics.getYawRadians() + mGyroOffsetRadians));
        mGyro.getSimState().setAngularVelocityZ(
                Math.toDegrees(mChassisPhysics.getAngularVelocityRadiansPerSecond()));
    }

    /** Logs the actual pose and debug values. */
    private void logOutputs() {
        Logger.recordOutput(SimulationKeyConstants.kActualPoseKey, mChassisPhysics.getPose());
        Logger.recordOutput(SimulationKeyConstants.kSpeedMetersPerSecondKey,
                mChassisPhysics.getSpeedMetersPerSecond());
        // Distance between where the robot really is and where it thinks it is.
        Logger.recordOutput(SimulationKeyConstants.kOdometryErrorMetersKey,
                mChassisPhysics.getPose().getTranslation()
                        .getDistance(mEstimatedPoseSupplier.get().getTranslation()));
        for (int moduleIndex = 0; moduleIndex < mModules.length; moduleIndex++) {
            Logger.recordOutput(SimulationKeyConstants.kModuleKey + moduleIndex + "SlipMetersPerSecond",
                    mChassisPhysics.getWheelSlipMetersPerSecond(moduleIndex));
            Logger.recordOutput(SimulationKeyConstants.kModuleKey + moduleIndex + "DriveVolts",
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
        for (SimpleMotorSimulation steeringSimulation : mSteeringSimulations) {
            totalCurrent += steeringSimulation.getCurrentDrawAmps();
        }
        return totalCurrent;
    }
}
