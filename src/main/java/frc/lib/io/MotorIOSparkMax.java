// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import org.littletonrobotics.junction.Logger;

import org.littletonrobotics.junction.Logger;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import frc.lib.sim.mechanisms.MechanismSimulation;

/**
 * A SPARK MAX that has already been configured by the robot's IO factory. Call
 * {@link #withSimulation} to run it against a physics model in the simulator.
 */
public class MotorIOSparkMax implements AutoCloseable {

    private static final double kSecondsPerMinute = 60.0;

    protected final SparkMax mMotor;

    // Simulation only; mMechanism stays null on the real robot.
    private SparkMaxSim mSimState;
    private MechanismSimulation mMechanism;
    private double mSimAppliedVolts;

    public MotorIOSparkMax(SparkMax motor) {
        mMotor = motor;
    }

    /**
     * Simulates this motor with a WPILib {@link MechanismSimulation}.
     *
     * @param gearbox   the motor model (e.g. {@code DCMotor.getNEO(1)})
     * @param mechanism the physics of what it drives (it also knows the gear ratio)
     */
    public MotorIOSparkMax withSimulation(DCMotor gearbox, MechanismSimulation mechanism) {
        mSimState = new SparkMaxSim(mMotor, gearbox);
        mSimState.useDriverStationEnable();
        mMechanism = mechanism;
        return this;
    }

    /** Call once per loop: steps the simulation (if any). */
    public void update() {
        if (mMechanism != null) {
            double batteryVoltage = RobotController.getBatteryVoltage();
            // Voltage = the controller's output fraction times the battery voltage (0 when disabled).
            mSimAppliedVolts = DriverStation.isEnabled() ? mSimState.getAppliedOutput() * batteryVoltage : 0;
            mMechanism.update(mSimAppliedVolts, TimedRobot.kDefaultPeriod);
            // SparkMaxSim wants the velocity in RPM.
            mSimState.iterate(mMechanism.getRotorVelocityRps() * kSecondsPerMinute, batteryVoltage,
                    TimedRobot.kDefaultPeriod);
        }
    }

    public boolean isConnected() {
        return true;
    }

    /** Mechanism position in rotations (the same as the motor-side position: no ratio is applied). */
    public double getPositionRotations() {
        return getRotorPositionRotations();
    }

    /** Motor-side position in rotations. */
    public double getRotorPositionRotations() {
        return mMotor.getEncoder().getPosition();
    }

    /** Motor-side velocity in rotations per second. */
    public double getVelocityRps() {
        return mMotor.getEncoder().getVelocity() / kSecondsPerMinute;
    }

    public double getAppliedVolts() {
        return mMechanism != null ? mSimAppliedVolts : mMotor.getAppliedOutput() * mMotor.getBusVoltage();
    }

    public double getSupplyCurrentAmps() {
        return mMechanism != null ? mMechanism.getCurrentDrawAmps() : mMotor.getOutputCurrent();
    }

    /** Records this motor's readings to the log under {@code prefix}. */
    public void log(String prefix) {
        Logger.recordOutput(prefix + "/Connected", isConnected());
        Logger.recordOutput(prefix + "/PositionRotations", getPositionRotations());
        Logger.recordOutput(prefix + "/RotorPositionRotations", getRotorPositionRotations());
        Logger.recordOutput(prefix + "/VelocityRps", getVelocityRps());
        Logger.recordOutput(prefix + "/AppliedVolts", getAppliedVolts());
        Logger.recordOutput(prefix + "/SupplyCurrentAmps", getSupplyCurrentAmps());
    }

    public void setDutyCycle(double dutyCycle) {
        mMotor.set(dutyCycle);
    }

    /** Releases the device (REV allows one instance per CAN ID). */
    @Override
    public void close() {
        mMotor.close();
    }
}
