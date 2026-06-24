// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;

public class NeckTransporter extends SubsystemBase implements AutoCloseable {
  private SparkMax mMotor;

  private DigitalInput mBallInEntranceToShooterSwitch;

  public NeckTransporter() {
    mMotor = new SparkMax(RobotMap.NeckTransportMap.kMotorPort, MotorType.kBrushless);
    mBallInEntranceToShooterSwitch = new DigitalInput(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
  }

  public void transport(double speed) {
    mMotor.set(speed);
  }

  public boolean isBallInEntranceToShooter() {
    return mBallInEntranceToShooterSwitch.get();
  }

  @Override
  public void close() {
    mMotor.close();
    mBallInEntranceToShooterSwitch.close();
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean(DashboardConstants.NeckConstants.kPhotoSwitchPort,
    
        mBallInEntranceToShooterSwitch.get());
  }
}
