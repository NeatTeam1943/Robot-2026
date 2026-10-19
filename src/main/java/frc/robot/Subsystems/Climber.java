// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.SimulationConstants.ClimberSimulationConstants;
import frc.robot.IO.MotorIO;
import frc.robot.IO.MotorIOInputsAutoLogged;
import frc.robot.IO.SwitchIO;
import frc.robot.IO.SwitchIOInputsAutoLogged;

public class Climber extends SubsystemBase {

  private final MotorIO mMotorIO;
  private final SwitchIO mLimitSwitchIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();
  private final SwitchIOInputsAutoLogged mSwitchInputs = new SwitchIOInputsAutoLogged();

  /** Creates a new Climb. */
  public Climber(MotorIO motorIO, SwitchIO limitSwitchIO) {
    mMotorIO = motorIO;
    mLimitSwitchIO = limitSwitchIO;
    resetClimberPosition();
    updateInputs();
  }

  public void climb(double speed) {
    mMotorIO.setDutyCycle(speed);
  }

  public double getClimberPosition() {
    return mMotorInputs.rotorPositionRotations;
  }

  public void resetClimberPosition() {
    mMotorIO.setPosition(0);
  }

  public boolean getClimberLimitSwitch() {
    return mSwitchInputs.value;
  }

  private void updateInputs() {
    mMotorIO.updateInputs(mMotorInputs);
    mLimitSwitchIO.updateInputs(mSwitchInputs);
    Logger.processInputs("Climber/Motor", mMotorInputs);
    Logger.processInputs("Climber/LimitSwitch", mSwitchInputs);
  }

  @Override
  public void periodic() {
    updateInputs();
    Logger.recordOutput(DashboardConstants.ClimberConstans.kClimberPositionKey, getClimberPosition());
  }

  /* ---------------------------- Simulation ---------------------------- */

  /** Battery current drawn by the climber motor, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }

  /** Robot-relative pose: the climber model raised by how far it has opened. */
  public Pose3d getSimulationComponentPose() {
    double openedFraction = getClimberPosition() / ClimberConstants.kOpenedRotations;
    return new Pose3d(0, 0, openedFraction * ClimberSimulationConstants.kTravelMeters, new Rotation3d());
  }
}
