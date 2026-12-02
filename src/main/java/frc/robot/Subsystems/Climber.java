// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import ManagedDevices.Motors.ManagedTalonFX;
import Managers.ComponentRegistry.Axis;
import Managers.ComponentRegistry.RotationAxis;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;

public class Climber extends SubsystemBase {
  private TalonFX mMotor;

  /** Creates a new Climb. */
  public Climber() {
    mMotor = new ManagedTalonFX(RobotMap.ClimbMap.kMotorPort, "ClimberMotor").withSim()
        .withRotatingComponent(new Axis(-0.53, -0.215, 0.05), RotationAxis.Y); // Component 0
  }

  public void climb(double speed) {
    mMotor.set(speed);
  }

  public double getClimberPosition() {
    return mMotor.getRotorPosition().getValueAsDouble();
  }

  public void resetClimberPosition() {
    mMotor.setPosition(0);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(DashboardConstants.ClimberConstans.kClimberPositionKey, getClimberPosition());
  }
}
