// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.IntakeConstants;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IntakeConstants;


public class Intake extends SubsystemBase {
  
  private TalonFX mIntakeMotor;
  private TalonFX mAxisMotor;

  private DigitalInput mResetEncoderSwitch;

  public Intake() {
    mIntakeMotor = new TalonFX(RobotMap.IntakeMap.kMotorPort);
    mAxisMotor = new TalonFX(RobotMap.IntakeMap.kAxisPort);

    mAxisMotor.getConfigurator()
        .apply(IntakeConstants.IntakeAxisConstnats.AxisMotorSlotConfigs.SlotConfigs.slot0Configs);

    mAxisMotor.getConfigurator()
        .apply(RobotMap.IntakeMap.kIntakeAxisMotorFeedbackConfigs);
    mResetEncoderSwitch = new DigitalInput(RobotMap.IntakeMap.kMagnetSwitchPort);
  }

  public void setAxisEncoderValue(double position) {
    mAxisMotor.setPosition(position);
  }

  public void resetAxisEncoder() {
    setAxisEncoderValue(0);
  }

  public boolean isAtAxisZeroP() {
    return mResetEncoderSwitch.get();
  }

  public void intake(double speed) {
    mIntakeMotor.set(speed);

  }

  public void rotateIntake(double speed) {
    mAxisMotor.set(speed);
  }

  public void setIntakeAxisPosition(double position) {
    mAxisMotor.setControl(new MotionMagicExpoTorqueCurrentFOC(position));
  }

  public double getIntakeAxisPosition() {
    return mAxisMotor.getPosition().getValueAsDouble();
  }

  @Override
  public void periodic() {
    if (isAtAxisZeroPoint()) {
      resetAxisEncoder();
    }
  }
}
