// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import com.revrobotics.spark.SparkMax;

/** A SPARK MAX that has already been configured by the robot's IO factory. */
public class MotorIOSparkMax implements MotorIO {

    private static final double kSecondsPerMinute = 60.0;

    protected final SparkMax mMotor;

    public MotorIOSparkMax(SparkMax motor) {
        mMotor = motor;
    }

    @Override
    public void updateInputs(MotorIOInputs inputs) {
        inputs.connected = true;
        inputs.rotorPositionRotations = mMotor.getEncoder().getPosition();
        inputs.positionRotations = inputs.rotorPositionRotations;
        inputs.velocityRps = mMotor.getEncoder().getVelocity() / kSecondsPerMinute;
        inputs.appliedVolts = mMotor.getAppliedOutput() * mMotor.getBusVoltage();
        inputs.supplyCurrentAmps = mMotor.getOutputCurrent();
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        mMotor.set(dutyCycle);
    }
}
