// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import frc.robot.Subsystems.Swerve.SwerveCTREConfigs;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.util.SwerveModuleConstants;

/**
 * Two TalonFXs and a CANcoder. The simulator drives the same objects through their sim
 * states (see {@link SwerveSimulation}), so this one class serves the robot and the simulator.
 */
public class ModuleIOTalonFX implements ModuleIO {

    private static final double kSignalFrequencyHz = 50.0;

    private static final SwerveCTREConfigs sConfigs = new SwerveCTREConfigs();

    private final Rotation2d mAngleOffset;
    private final TalonFX mDriveMotor;
    private final TalonFX mAngleMotor;
    private final CANcoder mAngleEncoder;

    private final StatusSignal<Angle> mDrivePosition;
    private final StatusSignal<AngularVelocity> mDriveVelocity;
    private final StatusSignal<Voltage> mDriveVolts;
    private final StatusSignal<Current> mDriveCurrent;
    private final StatusSignal<Angle> mTurnPosition;
    private final StatusSignal<AngularVelocity> mTurnVelocity;
    private final StatusSignal<Voltage> mTurnVolts;
    private final StatusSignal<Angle> mCancoderPosition;

    private final VelocityVoltage mDriveVelocityControl = new VelocityVoltage(0);
    private final PositionVoltage mTurnPositionControl = new PositionVoltage(0);

    public ModuleIOTalonFX(SwerveModuleConstants moduleConstants) {
        mAngleOffset = moduleConstants.angleOffset;

        mAngleEncoder = new CANcoder(moduleConstants.cancoderID);
        mAngleEncoder.getConfigurator().apply(sConfigs.swerveCANcoderConfig);

        mAngleMotor = new TalonFX(moduleConstants.angleMotorID);
        mAngleMotor.getConfigurator().apply(sConfigs.swerveAngleFXConfig);
        if (RobotBase.isSimulation()) {
            writeSimCANcoder(0, 0);
            mAngleMotor.setPosition(0);
        } else {
            resetToAbsolute();
        }

        mDriveMotor = new TalonFX(moduleConstants.driveMotorID);
        mDriveMotor.getConfigurator().apply(sConfigs.swerveDriveFXConfig);
        mDriveMotor.getConfigurator().setPosition(0.0);

        mDrivePosition = mDriveMotor.getPosition();
        mDriveVelocity = mDriveMotor.getVelocity();
        mDriveVolts = mDriveMotor.getMotorVoltage();
        mDriveCurrent = mDriveMotor.getSupplyCurrent();
        mTurnPosition = mAngleMotor.getPosition();
        mTurnVelocity = mAngleMotor.getVelocity();
        mTurnVolts = mAngleMotor.getMotorVoltage();
        mCancoderPosition = mAngleEncoder.getAbsolutePosition();
        BaseStatusSignal.setUpdateFrequencyForAll(kSignalFrequencyHz, mDrivePosition, mDriveVelocity, mDriveVolts,
                mDriveCurrent, mTurnPosition, mTurnVelocity, mTurnVolts, mCancoderPosition);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        inputs.driveConnected = BaseStatusSignal
                .refreshAll(mDrivePosition, mDriveVelocity, mDriveVolts, mDriveCurrent).isOK();
        inputs.drivePositionRotations = mDrivePosition.getValueAsDouble();
        inputs.driveVelocityRps = mDriveVelocity.getValueAsDouble();
        inputs.driveAppliedVolts = mDriveVolts.getValueAsDouble();
        inputs.driveSupplyCurrentAmps = mDriveCurrent.getValueAsDouble();

        inputs.turnConnected = BaseStatusSignal
                .refreshAll(mTurnPosition, mTurnVelocity, mTurnVolts, mCancoderPosition).isOK();
        inputs.turnPositionRotations = mTurnPosition.getValueAsDouble();
        inputs.turnVelocityRps = mTurnVelocity.getValueAsDouble();
        inputs.turnAppliedVolts = mTurnVolts.getValueAsDouble();
        inputs.cancoderRotations = mCancoderPosition.getValueAsDouble();
    }

    @Override
    public void setDriveVelocity(double wheelRps, double feedForwardVolts) {
        mDriveMotor.setControl(mDriveVelocityControl.withVelocity(wheelRps).withFeedForward(feedForwardVolts));
    }

    @Override
    public void setTurnPosition(double rotations) {
        mAngleMotor.setControl(mTurnPositionControl.withPosition(rotations));
    }

    @Override
    public void resetToAbsolute() {
        double absolutePosition = mAngleEncoder.getAbsolutePosition().getValueAsDouble()
                - mAngleOffset.getRotations();
        mAngleMotor.setPosition(absolutePosition);
    }

    /* ---- For SwerveSimulation, which writes simulated sensor values into these devices ---- */

    public TalonFX getDriveMotor() {
        return mDriveMotor;
    }

    public TalonFX getAngleMotor() {
        return mAngleMotor;
    }

    /** Sensor offset matches the calibrated real CANcoder mounting offset. */
    public void writeSimCANcoder(double angleRotations, double velocityRps) {
        var sim = mAngleEncoder.getSimState();
        sim.setSupplyVoltage(RobotController.getBatteryVoltage());
        sim.setRawPosition(angleRotations + mAngleOffset.getRotations());
        sim.setVelocity(velocityRps);
    }
}
