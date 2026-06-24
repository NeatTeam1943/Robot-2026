// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

import java.io.Closeable;

import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;

public class IntakeAxis extends SubsystemBase implements Closeable {

  private TalonFX mAxisMotor;

  private DigitalInput mIntakeFoldedMagnetSwitch;

  boolean wasFolded = false;

  public IntakeAxis() {

    mAxisMotor = new TalonFX(RobotMap.IntakeMap.intakeAxis.kAxisPort);

    mAxisMotor.getConfigurator()
        .apply(IntakeConstants.IntakeAxisConstants.AxisMotorSlotConfigs.SlotConfigs.slot0Configs);

    mAxisMotor.getConfigurator()
        .apply(RobotMap.IntakeMap.intakeAxis.kIntakeAxisMotorFeedbackConfigs);

    mIntakeFoldedMagnetSwitch = new DigitalInput(RobotMap.IntakeMap.intakeAxis.kMagnetSwitchPort);
  }

  public void moveIntake(double speed) {
    mAxisMotor.set(speed);
  }

  public void setTargetPosition(double position) {
    mAxisMotor.setControl(new MotionMagicExpoDutyCycle(position));
  }

  public void stopAxis() {
    mAxisMotor.set(0);
  }

  public boolean isExtended() {
    return Math.abs(getIntakeAxisPosition()) >= IntakeConstants.IntakeAxisConstants.kExtendedAngle;
  }

  private void setAxisEncoderValue(double position) {
    mAxisMotor.setPosition(position);
  }

  private void resetAxisEncoder() {
    setAxisEncoderValue(0);
  }

  public double getIntakeAxisPosition() {
    return mAxisMotor.getPosition().getValueAsDouble();
  }

  public boolean isFolded() {
    return !mIntakeFoldedMagnetSwitch.get();
  }

  @Override
  public void periodic() {
    if (isFolded() && !wasFolded) {
      resetAxisEncoder();
      wasFolded = true;
    } else if (!isFolded()) {
      wasFolded = false;
    }
    SmartDashboard.putBoolean("wasFolded", wasFolded);
    SmartDashboard.putNumber(DashboardConstants.IntakeConstants.kintakeencoder, getIntakeAxisPosition());
    SmartDashboard.putBoolean("Port " + RobotMap.IntakeMap.intakeAxis.kMagnetSwitchPort + "/IntakeAxis",
        mIntakeFoldedMagnetSwitch.get());
  }

  public void close() {
    mAxisMotor.close();
    mIntakeFoldedMagnetSwitch.close();
  }

public void foldIntake(double d) {
    // TODO: Auto-generated method stub
    throw new UnsupportedOperationException("Unimplemented method 'foldIntake'");
}
}
