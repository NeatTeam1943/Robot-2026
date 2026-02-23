// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import java.io.Closeable;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;

public class Climber extends SubsystemBase implements Closeable {
  private TalonFX mMotor;
  
  /** Creates a new Climb. */
  public Climber () {
    mMotor = new TalonFX(RobotMap.ClimbMap.kMotorPort);
  }

  public void climb(double speed){
    mMotor.set(speed);
  }

  public double getClimberPosition(){
    return mMotor.getRotorPosition().getValueAsDouble();
  }

  public void setClimberPosition(double position){
    mMotor.setPosition(position);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
  
  @Override
  public void close() {
    mMotor.close();
  }
}
