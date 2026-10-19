// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.IO.MotorIO;
import frc.robot.IO.MotorIOInputsAutoLogged;

public class Intake extends SubsystemBase {

  private final MotorIO mIntakeMotorIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();

  public Intake(MotorIO intakeMotorIO) {
    mIntakeMotorIO = intakeMotorIO;
  }

  public void intake(double speed) {
    mIntakeMotorIO.setDutyCycle(speed);
  }

  @Override
  public void periodic() {
    mIntakeMotorIO.updateInputs(mMotorInputs);
    Logger.processInputs("Intake/Motor", mMotorInputs);
  }

  /** True while the rollers are pulling balls in (a positive output; reversing pushes them out). */
  public boolean isRunning() {
    return mMotorInputs.appliedVolts > FuelSimulationConstants.kTransportOutputThreshold
        * SimulationConstants.kNominalVoltage;
  }

  /** Battery current drawn by the rollers, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }
}
