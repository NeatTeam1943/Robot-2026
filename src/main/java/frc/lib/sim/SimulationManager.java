// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Robot-independent simulation glue: battery sag, 3D component poses and any extra per-loop simulation
 * (game pieces, ...). Each subsystem still owns its own physics; register them here once.
 *
 * <pre>
 * SimulationManager sim = new SimulationManager()
 *         .addCurrentDraw(shooter::getSupplyCurrentAmps)
 *         .addCurrentDraw(intake::getSupplyCurrentAmps)
 *         .addComponentPose(turret::getSimulationComponentPose)  // model_0.glb
 *         .addComponentPose(arm::getSimulationComponentPose)     // model_1.glb
 *         .addUpdatable(gamePieceSimulation::update);
 * // in Robot.simulationPeriodic(): sim.update();
 * </pre>
 *
 * Component poses are published in registration order, which must match the AdvantageScope
 * {@code model_N.glb} order.
 */
public final class SimulationManager {

    /* Topics and dashboard keys (the AdvantageScope 3D view reads the component poses). */
    public static final String kComponentPosesKey = "Robot/ComponentPoses";
    public static final String kZeroComponentPosesKey = "Robot/ZeroComponentPoses";
    public static final String kZeroComponentsKey = "Simulation/ZeroComponents";
    public static final String kTotalCurrentAmpsKey = "Simulation/TotalCurrentAmps";
    public static final String kBatteryVoltsKey = "Simulation/BatteryVolts";

    private static final double kDefaultMinimumBatteryVoltage = 6.0;

    private final List<DoubleSupplier> mCurrentSuppliers = new ArrayList<>();
    private final List<Supplier<Pose3d>> mComponentPoseSuppliers = new ArrayList<>();
    private final List<Runnable> mUpdatables = new ArrayList<>();
    private double mMinimumBatteryVoltage = kDefaultMinimumBatteryVoltage;
    private Pose3d[] mZeroComponentPoses = new Pose3d[0];
    private boolean mStarted = false;

    /** A subsystem's current draw in amps; all of them are added up to sag the battery. */
    public SimulationManager addCurrentDraw(DoubleSupplier currentAmps) {
        mCurrentSuppliers.add(currentAmps);
        return this;
    }

    /** A moving part's robot-relative 3D pose. The order of calls is the model_N.glb order. */
    public SimulationManager addComponentPose(Supplier<Pose3d> robotRelativePose) {
        mComponentPoseSuppliers.add(robotRelativePose);
        return this;
    }

    /** Anything else that must be stepped every loop after the subsystems (e.g. a game piece simulation). */
    public SimulationManager addUpdatable(Runnable update) {
        mUpdatables.add(update);
        return this;
    }

    /** Floor for the simulated battery so heavy loads don't cause a brownout. */
    public SimulationManager withMinimumBatteryVoltage(double volts) {
        mMinimumBatteryVoltage = volts;
        return this;
    }

    /** Called after CommandScheduler has updated every subsystem's simulationPeriodic. */
    public void update() {
        if (!mStarted) {
            start();
        }
        updateBattery();
        for (Runnable updatable : mUpdatables) {
            updatable.run();
        }
        displayComponentPoses();
    }

    private void start() {
        mStarted = true;
        mZeroComponentPoses = new Pose3d[mComponentPoseSuppliers.size()];
        java.util.Arrays.fill(mZeroComponentPoses, new Pose3d());
        SmartDashboard.putBoolean(kZeroComponentsKey, false);
        // The zero poses never change, so publish them only once.
        Logger.recordOutput(kZeroComponentPosesKey, mZeroComponentPoses);
    }

    /** Sags the simulated battery voltage according to the total current drawn. */
    private void updateBattery() {
        double totalCurrent = 0;
        for (DoubleSupplier currentSupplier : mCurrentSuppliers) {
            totalCurrent += currentSupplier.getAsDouble();
        }
        double batteryVoltage = BatterySim.calculateDefaultBatteryLoadedVoltage(totalCurrent);
        RoboRioSim.setVInVoltage(Math.max(mMinimumBatteryVoltage, batteryVoltage));
        Logger.recordOutput(kTotalCurrentAmpsKey, totalCurrent);
        Logger.recordOutput(kBatteryVoltsKey, RobotController.getBatteryVoltage());
    }

    /** Publishes the moving parts' poses for the 3D robot view. */
    private void displayComponentPoses() {
        // The dashboard toggle shows the model with every part at zero, which helps when calibrating CAD pivots.
        if (SmartDashboard.getBoolean(kZeroComponentsKey, false)) {
            Logger.recordOutput(kComponentPosesKey, mZeroComponentPoses);
            return;
        }
        Pose3d[] poses = new Pose3d[mComponentPoseSuppliers.size()];
        for (int i = 0; i < poses.length; i++) {
            poses[i] = mComponentPoseSuppliers.get(i).get();
        }
        Logger.recordOutput(kComponentPosesKey, poses);
    }
}
