// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import edu.wpi.first.wpilibj2.command.Command;

public class Intake extends SubsystemBase {
  /** Creates a new Intake. */
  private TalonFX mIntakeMotor;
  private TalonFX mAxisMotor;

  private DigitalInput mResetEncoderSwitch;
  public boolean ResetEncoder;
  
  public Intake() {
    mIntakeMotor = new TalonFX(RobotMap.IntakeMap.kMotorPort);
    mAxisMotor = new TalonFX(RobotMap.IntakeMap.kAxisPort);

    mResetEncoderSwitch = new DigitalInput(RobotMap.IntakeMap.kMagnetSwitchPort);
  }

  public Command resetIntakeLocation() {
    return runOnce(() -> mAxisMotor.setPosition(0));
  }

  public boolean isAtBase(){
      return mResetEncoderSwitch.get();
  }

  public void intake(double speed){
    mIntakeMotor.set(speed);
    
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
