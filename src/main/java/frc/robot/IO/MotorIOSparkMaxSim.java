// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.IO;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Utils.Simulation.mechanisms.MechanismSimulation;

/** A simulated SPARK MAX driving a WPILib {@link MechanismSimulation}. */
public class MotorIOSparkMaxSim extends MotorIOSparkMax {

    private static final double kSecondsPerMinute = 60.0;

    private final SparkMaxSim mSimState;
    private final MechanismSimulation mMechanism;
    private final double mGearRatio;
    private double mAppliedVolts;

    public MotorIOSparkMaxSim(SparkMax motor, DCMotor gearbox, MechanismSimulation mechanism, double gearRatio) {
        super(motor);
        mSimState = new SparkMaxSim(motor, gearbox);
        mSimState.useDriverStationEnable();
        mMechanism = mechanism;
        mGearRatio = gearRatio;
    }

    @Override
    public void updateInputs(MotorIOInputs inputs) {
        double batteryVoltage = RobotController.getBatteryVoltage();
        // Voltage = the controller's output fraction times the battery voltage (0 when disabled).
        mAppliedVolts = DriverStation.isEnabled() ? mSimState.getAppliedOutput() * batteryVoltage : 0;
        mMechanism.setInputVoltage(mAppliedVolts);
        mMechanism.updateMotor(SimulationConstants.kLoopPeriodSeconds);
        double rotorRps = mMechanism.getMechanismVelocityAnglesPerSecond().getRadians() * mGearRatio / (2 * Math.PI);
        // SparkMaxSim wants the velocity in RPM.
        mSimState.iterate(rotorRps * kSecondsPerMinute, batteryVoltage, SimulationConstants.kLoopPeriodSeconds);
        super.updateInputs(inputs);
        inputs.appliedVolts = mAppliedVolts;
        inputs.supplyCurrentAmps = mMechanism.getCurrentDrawAmps();
    }
}
