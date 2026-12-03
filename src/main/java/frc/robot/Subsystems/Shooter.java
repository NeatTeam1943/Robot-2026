// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import java.io.Closeable;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import ManagedDevices.Motors.TalonFX.ManagedTalonFXNonLinear;
import ManagedDevices.Switches.ManagedDigitalInput;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.RobotMap.ShooterMap;

public class Shooter extends SubsystemBase implements Closeable {

  private TalonFX mShooterMaster;
  private TalonFX mShooterFollower;
  private DigitalInput mBallDetectorSwitch;

  public Shooter() {
    mShooterMaster = new ManagedTalonFXNonLinear(ShooterMap.kMasterMotorPort, "ShooterMasterMotor").withSim();
    mShooterFollower = new ManagedTalonFXNonLinear(ShooterMap.kFollowerMotorPort, "ShooterFollowerMotor").withSim();

    mShooterMaster.getConfigurator().apply(ShooterConstants.SlotConfigs.slot0Configs);
    mShooterMaster.getConfigurator().apply(ShooterConstants.SlotConfigs.motorOutputConfigs);

    mShooterFollower.setControl(new Follower(mShooterMaster.getDeviceID(), MotorAlignmentValue.Opposed));

    mBallDetectorSwitch = new ManagedDigitalInput(ShooterMap.kBallDetectorSwitchPort, "ShooterBallDetectorSwitch")
        .withSim();
  }

  public void shoot(double speed) {
    mShooterMaster.set(speed);
  }

  public void shoot(VelocityVoltage velocityVoltage) {
    mShooterMaster.setControl(velocityVoltage);
  }

  public boolean isShooterLoaded() {
    return mBallDetectorSwitch.get();
  }

  public double getCurrentRps() {
    return mShooterMaster.getVelocity().getValueAsDouble();
  }

  public double getCurrentRpm() {
    return mShooterMaster.getVelocity().getValueAsDouble() * ShooterConstants.RpsClass.secPerMin;
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kShooterRpsKey, getCurrentRps());
    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kShootersRpmKey, getCurrentRpm());

  }

  @Override
  public void close() {
    mShooterMaster.close();
    mShooterFollower.close();
    mBallDetectorSwitch.close();
  }
}
