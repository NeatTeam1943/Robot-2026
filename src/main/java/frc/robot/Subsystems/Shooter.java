// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.RobotMap.ShooterMap;

public class Shooter extends SubsystemBase {

  private TalonFX mShooterMaster;
  private TalonFX mShooterFollower;
  private DigitalInput mBallDetectorSwitch;
  private VelocityVoltage velocity;

  public Shooter() {
    mShooterMaster = new TalonFX(ShooterMap.kMasterMotorPort);
    mShooterFollower = new TalonFX(ShooterMap.kFollowerMotorPort);

    
    mShooterMaster.getConfigurator().apply(ShooterConstants.SlotConfigs.slot0Configs);

    velocity = new VelocityVoltage(0);

    mShooterFollower.setControl(new Follower(mShooterMaster.getDeviceID(), MotorAlignmentValue.Opposed));

    mBallDetectorSwitch = new DigitalInput(ShooterMap.kBallDetectorSwitchPort);
  }

  public void shoot(double speed) {
    mShooterMaster.set(speed);
  }

  public void velocityShoot(double velocity) {
    System.out.println("Velocity : " + velocity );
    mShooterMaster.setControl(this.velocity.withVelocity(velocity));
  }

  public boolean isShooterLoaded() {
    return mBallDetectorSwitch.get();
  }

  public double getFlyWheelRps() {
    return mShooterMaster.getVelocity().getValueAsDouble();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kShooterRps, getFlyWheelRps());
  }
}
