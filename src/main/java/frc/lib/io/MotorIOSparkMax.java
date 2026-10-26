// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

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
public class MotorIOSparkMax implements MotorIO {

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

    @Override
    public void updateInputs(MotorIOInputs inputs) {
        if (mMechanism != null) {
            double batteryVoltage = RobotController.getBatteryVoltage();
            // Voltage = the controller's output fraction times the battery voltage (0 when disabled).
            mSimAppliedVolts = DriverStation.isEnabled() ? mSimState.getAppliedOutput() * batteryVoltage : 0;
            mMechanism.update(mSimAppliedVolts, TimedRobot.kDefaultPeriod);
            // SparkMaxSim wants the velocity in RPM.
            mSimState.iterate(mMechanism.getRotorVelocityRps() * kSecondsPerMinute, batteryVoltage, TimedRobot.kDefaultPeriod);
        }
        inputs.connected = true;
        inputs.rotorPositionRotations = mMotor.getEncoder().getPosition();
        inputs.positionRotations = inputs.rotorPositionRotations;
        inputs.velocityRps = mMotor.getEncoder().getVelocity() / kSecondsPerMinute;
        inputs.appliedVolts = mMotor.getAppliedOutput() * mMotor.getBusVoltage();
        inputs.supplyCurrentAmps = mMotor.getOutputCurrent();
        if (mMechanism != null) {
            inputs.appliedVolts = mSimAppliedVolts;
            inputs.supplyCurrentAmps = mMechanism.getCurrentDrawAmps();
        }
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        mMotor.set(dutyCycle);
    }
}
