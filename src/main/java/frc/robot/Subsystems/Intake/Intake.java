// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Intake;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;

public class Intake extends SubsystemBase {
  /** Creates a new Intake. */
  private TalonFX mMotor;
  private TalonFX mAxisMotor;
  private DigitalInput mMagnetSwitch;

  public Intake() {
    mMotor = new TalonFX(RobotMap.IntakeMap.kMotorPort);
    mAxisMotor = new TalonFX(0);
    mMagnetSwitch = new DigitalInput(3);
  }

  public double getAxisPosition() {
    return mAxisMotor.getPosition().getValueAsDouble();
  }

  public boolean isMagnetSwitchOn() {
    return mMagnetSwitch.get();
  }

  public void intake(double speed) {
    mMotor.set(speed);
    mAxisMotor.set(speed);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
