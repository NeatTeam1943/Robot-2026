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

public class StorageTransporter extends SubsystemBase {

  private final MotorIOTalonFX mMotorIO;

  public StorageTransporter(MotorIOTalonFX motorIO) {
    mMotorIO = motorIO;
  }

  public void transportStorage(double speed) {
    mMotorIO.setDutyCycle(speed);
  }

  @Override
  public void periodic() {
    mMotorIO.update();
    mMotorIO.log("StorageTransporter/Motor");
  }

  /** True while the storage transporter is driving balls toward the neck. */
  public boolean isSimulationFeedingNeck() {
    // The storage transporter drives toward the neck with a negative output (StorageTransportConstants.kSpeed).
    return mMotorIO.getAppliedVolts() < -FuelSimulationConstants.kTransportOutputThreshold
        * SimulationConstants.kNominalVoltage;
  }

  /** Battery current drawn by the storage roller, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorIO.getSupplyCurrentAmps();
  }

  public static StorageTransporter create() {
    MotorIOTalonFX motorIO;
    TalonFX motor = new TalonFX(RobotMap.StorageTransportConstants.kMotorPort);
    NeutralModeUtils.setBrake(motor);
    MotorIOTalonFX talon = new MotorIOTalonFX(motor);
    if (RobotMode.isSim()) {
      talon.withSimulation(new SimpleMotorSimulation(DCMotor.getFalcon500(1), RollerSimulationConstants.kGearRatio,
          RollerSimulationConstants.kInertia), ChassisReference.CounterClockwise_Positive);
    }
    motorIO = talon;
    return new StorageTransporter(motorIO);
  }
}
