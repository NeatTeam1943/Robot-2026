// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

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

public class Intake extends SubsystemBase {

  /* Simulation */
  private TalonMotorSimulation mMotorSimulation;


  private TalonFX mIntakeMotor;
  
  public Intake() {
    mIntakeMotor = new TalonFX(RobotMap.IntakeMap.intake.kMotorPort);
    NeutralModeUtils.setBrake(mIntakeMotor);
    if (RobotBase.isSimulation()) {
      initializeSimulation();
    }
  }

  public void intake(double speed) {
    mIntakeMotor.set(speed);

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }


  /* ---------------------------- Simulation ---------------------------- */

  /** Simulates the intake rollers as a free-spinning motor (no hard stops). */
  private void initializeSimulation() {
    mMotorSimulation = new TalonMotorSimulation(mIntakeMotor, DCMotor.getFalcon500(1),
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

  /** True while the rollers are pulling balls in (a positive output; reversing pushes them out). */
  public boolean isRunning() {
    return mMotorSimulation != null
        && mMotorSimulation.getAppliedVoltage() > FuelSimulationConstants.kTransportOutputThreshold
            * SimulationConstants.kNominalVoltage;
  }

  /** Battery current drawn by the simulated rollers, in amps. */
  public double getSimulationCurrentDraw() {
    return mMotorSimulation != null ? mMotorSimulation.getSupplyCurrentAmps() : 0;
  }
}
