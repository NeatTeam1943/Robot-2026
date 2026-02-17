// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.IntakeConstants;


public class IntakeAxis extends SubsystemBase {

  private TalonFX mAxisMotor;

  private DigitalInput mResetEncoderSwitch;

  public IntakeAxis() {

    mAxisMotor = new TalonFX(RobotMap.IntakeMap.intakeAxis.kAxisPort);

    mAxisMotor.getConfigurator()
        .apply(IntakeConstants.IntakeAxisConstnats.AxisMotorSlotConfigs.SlotConfigs.slot0Configs);

    mAxisMotor.getConfigurator()
        .apply(RobotMap.IntakeMap.intakeAxis.kIntakeAxisMotorFeedbackConfigs);

    mResetEncoderSwitch = new DigitalInput(RobotMap.IntakeMap.intakeAxis.kMagnetSwitchPort);
  }

  public void foldIntake(double speed) {
    mAxisMotor.set(speed);
  }

  public void changeIntakeAxisPosition(double position) {
    mAxisMotor.setControl(new MotionMagicExpoTorqueCurrentFOC(position));
  }

  public void setAxisEncoderValue(double position) {
    mAxisMotor.setPosition(position);
  }

  public void resetAxisEncoder() {
    setAxisEncoderValue(0);
  }

  public double getIntakeAxisPosition() {
    return mAxisMotor.getPosition().getValueAsDouble();
  }

  public boolean isFolded() {
    return mResetEncoderSwitch.get();
  }

  @Override
  public void periodic() {
    if (isFolded()) {
      resetAxisEncoder();
    }
  }
}
