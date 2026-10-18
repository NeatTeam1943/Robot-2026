// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.sim.ChassisReference;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Utils.Simulation.TalonMotorSimulation;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.RollerSimulationConstants;


import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Utils.NeutralModeUtils;

public class StorageTransporter extends SubsystemBase {

  /* Simulation */
  private TalonMotorSimulation mMotorSimulation;

  
  private TalonFX mMotor;

  public StorageTransporter() {
    mMotor = new TalonFX(RobotMap.StorageTransportConstants.kMotorPort);
    NeutralModeUtils.setBrake(mMotor);
  
    if (RobotBase.isSimulation()) {
      initializeSimulation();
    }
  }

  public void transportStorage(double speed) {
    mMotor.set(speed);
  }


  /* ---------------------------- Simulation ---------------------------- */

  /** Simulates the storage roller as a free-spinning motor (no hard stops). */
  private void initializeSimulation() {
    mMotorSimulation = new TalonMotorSimulation(mMotor, DCMotor.getFalcon500(1),
        RollerSimulationConstants.kGearRatio, RollerSimulationConstants.kInertia,
        RollerSimulationConstants.kCurrentLimitAmps,
        SimulationConstants.kUnboundedMinimum, SimulationConstants.kUnboundedMaximum,
        ChassisReference.CounterClockwise_Positive);
  }

  @Override
  public void simulationPeriodic() {
    if (mMotorSimulation == null) {
      return;
    }
    mMotorSimulation.update();
  }

  /** True while the storage transporter is driving balls toward the neck. */
  public boolean isSimulationFeedingNeck() {
    // The storage transporter drives toward the neck with a negative output (StorageTransportConstants.kSpeed).
    return mMotorSimulation != null
        && mMotorSimulation.getAppliedVoltage() < -FuelSimulationConstants.kTransportOutputThreshold
            * SimulationConstants.kNominalVoltage;
  }

  /** Battery current drawn by the simulated storage roller, in amps. */
  public double getSimulationCurrentDraw() {
    return mMotorSimulation != null ? mMotorSimulation.getSupplyCurrentAmps() : 0;
  }
}
