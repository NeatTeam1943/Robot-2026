// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Intake;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap.IntakeMap;
import frc.robot.constants.IntakeConstants;

public class Intake extends SubsystemBase {
  
  private TalonFX mIntakeMaster;
  private TalonFX mIntakeFollower;

  private AnalogInput mIntakeToTransportDistanceSensor;

  public Intake() {
    mIntakeMaster = new TalonFX(IntakeMap.kMasterMotorPort);
    mIntakeFollower = new TalonFX(IntakeMap.kFollowerMotorPort);

    mIntakeToTransportDistanceSensor = new AnalogInput(IntakeMap.kIntakeToTransportDistanceSensorPort);
  }

  public void intake() {
    mIntakeMaster.set(IntakeConstants.kIntakeSpeed);
    mIntakeFollower.set(IntakeConstants.kIntakeSpeed);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
