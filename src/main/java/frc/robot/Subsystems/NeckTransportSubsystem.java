// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import java.io.Closeable;
import java.io.IOException;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;

public class NeckTransportSubsystem extends SubsystemBase implements Closeable {
  private TalonFX mMotor;

  private DigitalInput mBallInEntranceToShooterSwitch;

  public NeckTransportSubsystem() {
    mMotor = new TalonFX(RobotMap.NeckTransportMap.kMotorPort);
    mBallInEntranceToShooterSwitch = new DigitalInput(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
  }

  public void transport(double speed) {
    mMotor.set(speed);
  }

  public boolean IsBallInEntranceToShooter() {
    return mBallInEntranceToShooterSwitch.get();
  }

  @Override
  public void close() {
        mMotor.close();
        mBallInEntranceToShooterSwitch.close();
  }

}
