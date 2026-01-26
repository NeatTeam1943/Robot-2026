// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.motorcontrol.MotorController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;

public class NeckTransportSubsystem extends SubsystemBase {
  private TalonFX mMotor;

  private DigitalInput mExitPhotoSwitch;
  private AnalogInput mEntryDistanceSwitch;

  public NeckTransportSubsystem() {
    mMotor = new TalonFX(RobotMap.NeckTransportMap.kMotorPort);
    mExitPhotoSwitch = new DigitalInput(RobotMap.NeckTransportMap.kPhotoSwitchPort);
    mEntryDistanceSwitch = new AnalogInput(RobotMap.NeckTransportMap.kDistanceSwitchPort);
  }

  public void transport(double speed) {
    mMotor.set(speed);
  }

  public boolean getPhotoSwitch() {
    return mExitPhotoSwitch.get();
  }

  public double getDistanceSwitch() {
    return mEntryDistanceSwitch.getValue();
  }
}
