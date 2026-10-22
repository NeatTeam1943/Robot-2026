// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.MathConstants;
import frc.robot.Constants.ShooterConstants;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOInputsAutoLogged;
import frc.lib.io.SwitchIO;
import frc.lib.io.SwitchIOInputsAutoLogged;

public class Shooter extends SubsystemBase {

  private final MotorIO mMotorIO;
  private final SwitchIO mBallDetectorIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();
  private final SwitchIOInputsAutoLogged mBallDetectorInputs = new SwitchIOInputsAutoLogged();

  public Shooter(MotorIO motorIO, SwitchIO ballDetectorIO) {
    mMotorIO = motorIO;
    mBallDetectorIO = ballDetectorIO;
    updateInputs();
  }

  public void shoot(double speed) {
    mMotorIO.setDutyCycle(speed);
  }

  /** Closed-loop flywheel speed, with the velocity feed forward added. */
  public void setVelocityRps(double rps) {
    mMotorIO.setVelocity(rps, ShooterConstants.VelocityConfigs.kVelocityKV * rps);
  }

  public void stopFlywheel() {
    mMotorIO.setDutyCycle(0);
  }

  /** Simulation only: a ball just left the flywheel, which slows it by this fraction of its speed. */
  public void applySimulationBallDrag(double fraction) {
    mMotorIO.applySimulatedSpeedLoss(fraction);
  }

  public boolean isShooterLoaded() {
    return mBallDetectorInputs.value;
  }

  public double getCurrentRps() {
    return mMotorInputs.velocityRps;
  }

  public double getCurrentRpm() {
    return mMotorInputs.velocityRps * MathConstants.kRpsToRpm;
  }

  /** Battery current drawn by the flywheel motors, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }

  private void updateInputs() {
    mMotorIO.updateInputs(mMotorInputs);
    mBallDetectorIO.updateInputs(mBallDetectorInputs);
    Logger.processInputs("Shooter/Motor", mMotorInputs);
    Logger.processInputs("Shooter/BallDetector", mBallDetectorInputs);
  }

  @Override
  public void periodic() {
    updateInputs();
    Logger.recordOutput(DashboardConstants.ShooterConstants.kShooterRpsKey, getCurrentRps());
    Logger.recordOutput(DashboardConstants.ShooterConstants.kShootersRpmKey, getCurrentRpm());
  }
}
