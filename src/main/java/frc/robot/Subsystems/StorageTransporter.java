// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.robot.Constants.SimulationConstants.RollerSimulationConstants;
import frc.lib.sim.mechanisms.SimpleMotorSimulation;
import edu.wpi.first.math.system.plant.DCMotor;
import com.ctre.phoenix6.sim.ChassisReference;
import frc.lib.io.MotorIOTalonFX;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.RobotMap;
import frc.robot.Constants.RobotMode;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOInputsAutoLogged;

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

  public static StorageTransporter create() {
    MotorIO motorIO = MotorIO.kNone;
    if (!RobotMode.isReplay()) {
      TalonFX motor = new TalonFX(RobotMap.StorageTransportConstants.kMotorPort);
      NeutralModeUtils.setBrake(motor);
      MotorIOTalonFX talon = new MotorIOTalonFX(motor);
      if (RobotMode.isSim()) {
        talon.withSimulation(new SimpleMotorSimulation(DCMotor.getFalcon500(1), RollerSimulationConstants.kGearRatio,
            RollerSimulationConstants.kInertia), ChassisReference.CounterClockwise_Positive);
      }
      motorIO = talon;
    }
    return new StorageTransporter(motorIO);
  }
}
