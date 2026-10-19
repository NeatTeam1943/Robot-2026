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

public class StorageTransporter extends SubsystemBase {

  private final MotorIO mMotorIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();

  public StorageTransporter(MotorIO motorIO) {
    mMotorIO = motorIO;
  }

  public void transportStorage(double speed) {
    mMotorIO.setDutyCycle(speed);
  }

  @Override
  public void periodic() {
    mMotorIO.updateInputs(mMotorInputs);
    Logger.processInputs("StorageTransporter/Motor", mMotorInputs);
  }

  /** True while the storage transporter is driving balls toward the neck. */
  public boolean isSimulationFeedingNeck() {
    // The storage transporter drives toward the neck with a negative output (StorageTransportConstants.kSpeed).
    return mMotorInputs.appliedVolts < -FuelSimulationConstants.kTransportOutputThreshold
        * SimulationConstants.kNominalVoltage;
  }

  /** Battery current drawn by the storage roller, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }
}
