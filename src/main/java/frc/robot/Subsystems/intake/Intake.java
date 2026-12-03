// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

import com.ctre.phoenix6.hardware.TalonFX;

import ManagedDevices.Motors.TalonFX.ManagedTalonFXNonLinear;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;

public class Intake extends SubsystemBase {

  private TalonFX mIntakeMotor;

  public Intake() {
    mIntakeMotor = new ManagedTalonFXNonLinear(RobotMap.IntakeMap.intake.kMotorPort, "IntakeMotor").withSim();
  }

  public void intake(double speed) {
    mIntakeMotor.set(speed);

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
