// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import java.io.Closeable;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.MathConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.RobotMap.ShooterMap;

public class Shooter extends SubsystemBase implements Closeable {

  private TalonFX mShooterMaster;
  private TalonFX mShooterFollower;
  private DigitalInput mBallDetectorSwitch;
  private final VelocityVoltage mVelocityControl = new VelocityVoltage(0);

  public Shooter() {
    mShooterMaster = new TalonFX(ShooterMap.kMasterMotorPort);
    mShooterFollower = new TalonFX(ShooterMap.kFollowerMotorPort);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0 = ShooterConstants.SlotConfigs.slot0Configs;
    config.MotorOutput = ShooterConstants.SlotConfigs.motorOutputConfigs;
    config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = ShooterConstants.VelocityConfigs.kClosedLoopRampPeriod;
    mShooterMaster.getConfigurator().apply(config);

    mShooterFollower.setControl(new Follower(mShooterMaster.getDeviceID(), MotorAlignmentValue.Opposed));

    mBallDetectorSwitch = new DigitalInput(ShooterMap.kBallDetectorSwitchPort);
  }

  public void shoot(double speed) {
    mShooterMaster.set(speed);
  }

  /** Reuses a single VelocityVoltage request so the closed-loop controller stays stable. */
  public void setVelocityRps(double rps) {
    mVelocityControl.Velocity = rps;
    mVelocityControl.FeedForward = ShooterConstants.VelocityConfigs.kVelocityKV * rps;
    mShooterMaster.setControl(mVelocityControl);
  }

  public void stopFlywheel() {
    mVelocityControl.Velocity = 0;
    mVelocityControl.FeedForward = 0;
    mShooterMaster.setControl(mVelocityControl);
    mShooterMaster.set(0);
  }

  public boolean isShooterLoaded() {
    return mBallDetectorSwitch.get();
  }

  public double getCurrentRps() {
    return mShooterMaster.getVelocity().getValueAsDouble();
  }
  
  public double getCurrentRpm() {
    return mShooterMaster.getVelocity().getValueAsDouble() * MathConstants.kRpsToRpm;
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kShooterRpsKey, getCurrentRps());
    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kShootersRpmKey, getCurrentRpm());
    SmartDashboard.putBoolean("Port " + RobotMap.ShooterMap.kBallDetectorSwitchPort + "/Shooter", mBallDetectorSwitch.get());

  }

  @Override
  public void close() {
    mShooterMaster.close();
    mShooterFollower.close();
    mBallDetectorSwitch.close();
  }
}
