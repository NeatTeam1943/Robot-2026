// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.sim.SparkMaxSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.RollerSimulationConstants;
import frc.robot.Utils.Simulation.MotorPhysics;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.Constants.DashboardConstants;

public class NeckTransporter extends SubsystemBase implements AutoCloseable {
  private SparkMax mMotor;

  /* Simulation */
  private SparkMaxSim mMotorSimulation;
  private MotorPhysics mMotorPhysics;
  private boolean mWasEnabled;
  private DIOSim mBallSwitchSimulation;

  private DigitalInput mBallInEntranceToShooterSwitch;

  public NeckTransporter() {
    mMotor = new SparkMax(RobotMap.NeckTransportMap.kMotorPort, MotorType.kBrushless);
    NeutralModeUtils.setBrake(mMotor);
    mBallInEntranceToShooterSwitch = new DigitalInput(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
    if (RobotBase.isSimulation()) {
      initializeSimulation();
    }
  }

  public void transport(double speed) {
    mMotor.set(speed);
  }

  public boolean isBallInEntranceToShooter() {
    return mBallInEntranceToShooterSwitch.get();
  }

  @Override
  public void close() {
    mMotor.close();
    mBallInEntranceToShooterSwitch.close();
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean(DashboardConstants.NeckConstants.kPhotoSwitchPort,
    
        mBallInEntranceToShooterSwitch.get());
  }


  /* ---------------------------- Simulation ---------------------------- */

  /**
   * Simulates the neck roller. It uses a SPARK MAX (not a TalonFX), so the
   * physics is run by {@link MotorPhysics} and fed back through SparkMaxSim.
   */
  private void initializeSimulation() {
    mMotorSimulation = new SparkMaxSim(mMotor, DCMotor.getNEO(1));
    mMotorSimulation.useDriverStationEnable();
    mMotorPhysics = new MotorPhysics(DCMotor.getNEO(1), RollerSimulationConstants.kGearRatio,
        RollerSimulationConstants.kInertia, RollerSimulationConstants.kCurrentLimitAmps,
        SimulationConstants.kUnboundedMinimum, SimulationConstants.kUnboundedMaximum);
    mBallSwitchSimulation = new DIOSim(mBallInEntranceToShooterSwitch);
    SmartDashboard.putBoolean(SimulationKeyConstants.kNeckHasBallKey, false);
    mBallSwitchSimulation.setValue(false);
  }

  @Override
  public void simulationPeriodic() {
    if (mMotorSimulation == null) {
      return;
    }
    // Voltage = the controller's output fraction times the battery voltage (0 when disabled).
    // Follow the real motor's brake/coast setting; it is re-read when the robot is enabled.
    if (DriverStation.isEnabled() && !mWasEnabled) {
      mMotorPhysics.setCoast(mMotor.configAccessor.getIdleMode() == IdleMode.kCoast);
    }
    mWasEnabled = DriverStation.isEnabled();
    double batteryVoltage = RobotController.getBatteryVoltage();
    double appliedVoltage = DriverStation.isEnabled() ? mMotorSimulation.getAppliedOutput() * batteryVoltage : 0;
    for (int step = 0; step < SimulationConstants.kSubstepCount; step++) {
      mMotorPhysics.update(appliedVoltage, SimulationConstants.kSubstepPeriodSeconds);
    }
    // SparkMaxSim wants the velocity in RPM (rotations/second * 60).
    mMotorSimulation.iterate(mMotorPhysics.getRotorVelocityRps() * 60, batteryVoltage,
        SimulationConstants.kLoopPeriodSeconds);
    // Tick this box on the dashboard to pretend a ball is at the neck entrance.
    mBallSwitchSimulation.setValue(SmartDashboard.getBoolean(SimulationKeyConstants.kNeckHasBallKey, false));
  }

  /** True while the neck is driving balls toward the shooter. */
  public boolean isSimulationFeedingShooter() {
    return mMotorSimulation != null
        && mMotorSimulation.getAppliedOutput() < FuelSimulationConstants.kFeedOutputThreshold;
  }

  /** Battery current drawn by the simulated neck roller, in amps. */
  public double getSimulationCurrentDraw() {
    return mMotorPhysics != null ? mMotorPhysics.getSupplyCurrentAmps() : 0;
  }
}
