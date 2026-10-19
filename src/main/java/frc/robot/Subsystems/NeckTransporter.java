// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.IO.MotorIO;
import frc.robot.IO.MotorIOInputsAutoLogged;
import frc.robot.IO.SwitchIO;
import frc.robot.IO.SwitchIOInputsAutoLogged;

public class NeckTransporter extends SubsystemBase {

  private final MotorIO mMotorIO;
  private final SwitchIO mBallSwitchIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();
  private final SwitchIOInputsAutoLogged mBallSwitchInputs = new SwitchIOInputsAutoLogged();

  public NeckTransporter(MotorIO motorIO, SwitchIO ballSwitchIO) {
    mMotorIO = motorIO;
    mBallSwitchIO = ballSwitchIO;
    updateInputs();
  }

  public void transport(double speed) {
    mMotorIO.setDutyCycle(speed);
  }

  public boolean isBallInEntranceToShooter() {
    return mBallSwitchInputs.value;
  }

  private void updateInputs() {
    mMotorIO.updateInputs(mMotorInputs);
    mBallSwitchIO.updateInputs(mBallSwitchInputs);
    Logger.processInputs("Neck/Motor", mMotorInputs);
    Logger.processInputs("Neck/BallSwitch", mBallSwitchInputs);
  }

  @Override
  public void periodic() {
    updateInputs();
  }

  /** True while the neck is driving balls toward the shooter. */
  public boolean isSimulationFeedingShooter() {
    return mMotorInputs.appliedVolts / SimulationConstants.kNominalVoltage
        < FuelSimulationConstants.kFeedOutputThreshold;
  }

  /** Battery current drawn by the neck roller, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }
}
