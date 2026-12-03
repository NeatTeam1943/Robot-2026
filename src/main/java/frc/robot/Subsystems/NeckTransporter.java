// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;

import ManagedDevices.Motors.SparkMax.ManagedSparkMaxNonLinear;
import ManagedDevices.Switches.ManagedDigitalInput;

import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;

public class NeckTransporter extends SubsystemBase implements AutoCloseable {
  private SparkMax mMotor;

  private DigitalInput mBallInEntranceToShooterSwitch;

  public NeckTransporter() {
    mMotor = new ManagedSparkMaxNonLinear(RobotMap.NeckTransportMap.kMotorPort, MotorType.kBrushless, DCMotor.getNEO(1),
        "NeckTransporterMotor").withSim();
    mBallInEntranceToShooterSwitch = new ManagedDigitalInput(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort,
        "NeckTransporterEntryPhotoSwitch").withSim();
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

}
