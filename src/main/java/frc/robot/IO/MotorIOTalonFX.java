// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.IO;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/** A TalonFX that has already been configured by {@link frc.robot.RobotIO}. */
public class MotorIOTalonFX implements MotorIO {

    private static final double kSignalFrequencyHz = 50.0;

    protected final TalonFX mMotor;

    private final StatusSignal<Angle> mPosition;
    private final StatusSignal<Angle> mRotorPosition;
    private final StatusSignal<AngularVelocity> mVelocity;
    private final StatusSignal<Voltage> mAppliedVolts;
    private final StatusSignal<Current> mSupplyCurrent;

    private final DutyCycleOut mDutyCycle = new DutyCycleOut(0);
    private final MotionMagicExpoDutyCycle mMotionMagic = new MotionMagicExpoDutyCycle(0);
    private final VelocityVoltage mVelocityControl = new VelocityVoltage(0);

    public MotorIOTalonFX(TalonFX motor) {
        mMotor = motor;
        mPosition = motor.getPosition();
        mRotorPosition = motor.getRotorPosition();
        mVelocity = motor.getVelocity();
        mAppliedVolts = motor.getMotorVoltage();
        mSupplyCurrent = motor.getSupplyCurrent();
        BaseStatusSignal.setUpdateFrequencyForAll(kSignalFrequencyHz, mPosition, mRotorPosition, mVelocity,
                mAppliedVolts, mSupplyCurrent);
    }

    @Override
    public void updateInputs(MotorIOInputs inputs) {
        inputs.connected = BaseStatusSignal
                .refreshAll(mPosition, mRotorPosition, mVelocity, mAppliedVolts, mSupplyCurrent).isOK();
        inputs.positionRotations = mPosition.getValueAsDouble();
        inputs.rotorPositionRotations = mRotorPosition.getValueAsDouble();
        inputs.velocityRps = mVelocity.getValueAsDouble();
        inputs.appliedVolts = mAppliedVolts.getValueAsDouble();
        inputs.supplyCurrentAmps = mSupplyCurrent.getValueAsDouble();
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        mMotor.setControl(mDutyCycle.withOutput(dutyCycle));
    }

    @Override
    public void setMotionMagicPosition(double rotations) {
        mMotor.setControl(mMotionMagic.withPosition(rotations));
    }

    @Override
    public void setVelocity(double rps, double feedForwardVolts) {
        mMotor.setControl(mVelocityControl.withVelocity(rps).withFeedForward(feedForwardVolts));
    }

    @Override
    public void setPosition(double rotations) {
        mMotor.setPosition(rotations);
    }
}
