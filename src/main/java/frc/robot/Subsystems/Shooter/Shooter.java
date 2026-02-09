// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Shooter;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap.ShooterMap;

public class Shooter extends SubsystemBase {
  
  public TalonFX mShooterMaster;
  public TalonFX mShooterFollower;
  private DigitalInput mBallOutPhotoSwitch;

  public Shooter() {
    mShooterMaster = new TalonFX(ShooterMap.kMasterMotorPort);
    mShooterFollower = new TalonFX(ShooterMap.kFollowerMotorPort);
    mBallOutPhotoSwitch = new DigitalInput(ShooterMap.kBallOutPhotoSwitchPort);
  }

  public void shoot(double speed) {
    mShooterMaster.set(speed);
    mShooterFollower.set(speed);
  }

  public boolean isBallInShooter() {
    return mBallOutPhotoSwitch.get();
  }

  @Override
  public void periodic() {
  }
}
