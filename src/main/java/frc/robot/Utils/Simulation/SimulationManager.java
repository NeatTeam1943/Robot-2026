// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.Simulation;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.robot.Constants.SimulationConstants;

/**
 * Shared battery and 3D telemetry only. Each subsystem owns its simulation
 * physics.
 *
 * <p>
 * Responsibilities:
 * <ul>
 * <li>Add up every subsystem's current draw and sag the simulated battery.</li>
 * <li>Update the fuel on the field.</li>
 * <li>Publish the turret and intake poses so AdvantageScope can draw the 3D
 * robot.</li>
 * </ul>
 */
public final class SimulationManager {

    /* Battery */
    private final DoubleSupplier[] mCurrentSuppliers; // one per subsystem, in amps

    /* 3D model poses */
    private final Supplier<Pose3d> mClimberPoseSupplier;
    private final Supplier<Pose3d> mTurretPoseSupplier;
    private final Supplier<Pose3d> mIntakePoseSupplier;

    /* Game pieces */
    private final FuelSimulation mFuelSimulation;
    private final Pose3d[] mZeroComponentPoses = { new Pose3d(), new Pose3d(), new Pose3d() };

    /**
     * @param currentSuppliers   the current draw (amps) of each simulated subsystem
     * @param climberPoseSupplier the climber's robot-relative 3D pose
     * @param turretPoseSupplier the turret's robot-relative 3D pose
     * @param intakePoseSupplier the intake's robot-relative 3D pose
     * @param fuelSimulation     the fuel on the field
     */
    public SimulationManager(DoubleSupplier[] currentSuppliers, Supplier<Pose3d> climberPoseSupplier,
            Supplier<Pose3d> turretPoseSupplier,
            Supplier<Pose3d> intakePoseSupplier, FuelSimulation fuelSimulation) {
        mFuelSimulation = fuelSimulation;
        mCurrentSuppliers = currentSuppliers;
        mClimberPoseSupplier = climberPoseSupplier;
        mTurretPoseSupplier = turretPoseSupplier;
        mIntakePoseSupplier = intakePoseSupplier;
        SmartDashboard.putBoolean(SimulationKeyConstants.kZeroComponentsKey, false);
        // The zero poses never change, so publish them only once.
        Logger.recordOutput(SimulationKeyConstants.kZeroComponentPosesKey, mZeroComponentPoses);
        displayComponentPoses();
    }

    /** Called after CommandScheduler has updated every subsystem's simulationPeriodic. */
    public void update() {
        updateBattery();
        mFuelSimulation.update();
        displayComponentPoses();
    }

    /** Sags the simulated battery voltage according to the total current drawn. */
    private void updateBattery() {
        double totalCurrent = 0;
        for (DoubleSupplier currentSupplier : mCurrentSuppliers) {
            totalCurrent += currentSupplier.getAsDouble();
        }
        double batteryVoltage = BatterySim.calculateDefaultBatteryLoadedVoltage(totalCurrent);
        // Never drop below the brownout floor so the simulation stays usable.
        RoboRioSim.setVInVoltage(Math.max(SimulationConstants.kMinimumBatteryVoltage, batteryVoltage));
        Logger.recordOutput(SimulationKeyConstants.kTotalCurrentAmpsKey, totalCurrent);
        Logger.recordOutput(SimulationKeyConstants.kBatteryVoltsKey, RobotController.getBatteryVoltage());
    }

    /** Publishes the moving parts' poses for the 3D robot view. */
    private void displayComponentPoses() {
        // The dashboard toggle lets you view the model with every part at zero, which
        // helps when calibrating the CAD pivots.
        if (SmartDashboard.getBoolean(SimulationKeyConstants.kZeroComponentsKey, false)) {
            Logger.recordOutput(SimulationKeyConstants.kComponentPosesKey, mZeroComponentPoses);
        } else {
            // Preserve model order: model_0.glb = climber; model_1.glb = turret;
            // model_2.glb = intake.
            Logger.recordOutput(SimulationKeyConstants.kComponentPosesKey, new Pose3d[] { mClimberPoseSupplier.get(),
                    mTurretPoseSupplier.get(), mIntakePoseSupplier.get() });
        }
    }
}
