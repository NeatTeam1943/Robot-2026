// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;

import com.ctre.phoenix6.sim.ChassisReference;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Utils.Simulation.TalonMotorSimulation;
import frc.robot.Constants.SimulationConstants.ShooterSimulationConstants;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.wpilibj.RobotController;


import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import java.io.Closeable;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.MathConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.RobotMap.ShooterMap;

public class Shooter extends SubsystemBase implements Closeable {

  /* Simulation */
  private TalonMotorSimulation mMotorSimulation;
  private DIOSim mSwitchSimulation;
  private TalonFXSimState mFollowerSimulation;


  private TalonFX mShooterMaster;
  private TalonFX mShooterFollower;
  private DigitalInput mBallDetectorSwitch;
  private final VelocityVoltage mVelocityControl = new VelocityVoltage(0);

  public Shooter() {
    mShooterMaster = new TalonFX(ShooterMap.kMasterMotorPort);
    mShooterFollower = new TalonFX(ShooterMap.kFollowerMotorPort);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0 = ShooterConstants.SlotConfigs.slot0Configs;
    config.MotorOutput = ShooterConstants.SlotConfigs.motorOutputConfigs;
    config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = ShooterConstants.VelocityConfigs.kClosedLoopRampPeriod;
    mShooterMaster.getConfigurator().apply(config);

    mShooterFollower.setControl(new Follower(mShooterMaster.getDeviceID(), MotorAlignmentValue.Opposed));

    mBallDetectorSwitch = new DigitalInput(ShooterMap.kBallDetectorSwitchPort);
  
    if (RobotBase.isSimulation()) {
      initializeSimulation();
    }
  }

  public void shoot(double speed) {
    mShooterMaster.set(speed);
  }

  /**
   * Reuses a single VelocityVoltage request so the closed-loop controller stays
   * stable.
   */
  public void setVelocityRps(double rps) {
    mVelocityControl.Velocity = rps;
    mVelocityControl.FeedForward = ShooterConstants.VelocityConfigs.kVelocityKV * rps;
    mShooterMaster.setControl(mVelocityControl);
  }

  public void stopFlywheel() {
    mVelocityControl.Velocity = 0;
    mVelocityControl.FeedForward = 0;
    mShooterMaster.setControl(mVelocityControl);
    mShooterMaster.set(0);
  }

  public boolean isShooterLoaded() {
    return mBallDetectorSwitch.get();
  }

  public double getCurrentRps() {
    return mShooterMaster.getVelocity().getValueAsDouble();
  }

  public double getCurrentRpm() {
    return mShooterMaster.getVelocity().getValueAsDouble() * MathConstants.kRpsToRpm;
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kShooterRpsKey, getCurrentRps());
    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kShootersRpmKey, getCurrentRpm());

  }

  @Override
  public void close() {
    mShooterMaster.close();
    mShooterFollower.close();
    mBallDetectorSwitch.close();
  }


  /* ---------------------------- Simulation ---------------------------- */

  /**
   * Simulates the flywheel. The master and follower are modeled together as one
   * motor with {@code kMotorCount} motors' worth of torque.
   */
  private void initializeSimulation() {
    mMotorSimulation = new TalonMotorSimulation(mShooterMaster,
        DCMotor.getFalcon500(ShooterSimulationConstants.kMotorCount),
        1.0, ShooterSimulationConstants.kInertia, ShooterSimulationConstants.kCurrentLimitAmps,
        SimulationConstants.kUnboundedMinimum, SimulationConstants.kUnboundedMaximum,
        ChassisReference.CounterClockwise_Positive);
    mSwitchSimulation = new DIOSim(mBallDetectorSwitch);
    // The follower is mounted opposed to the master, so its direction is reversed.
    mFollowerSimulation = mShooterFollower.getSimState();
    mFollowerSimulation.Orientation = ChassisReference.Clockwise_Positive;
    // Tick this box on the dashboard to pretend a ball is in the shooter.
    SmartDashboard.putBoolean(SimulationKeyConstants.kShooterLoadedKey, false);
    updateSimulationSensors();
  }

  @Override
  public void simulationPeriodic() {
    if (mMotorSimulation == null) {
      return;
    }
    mMotorSimulation.update();
    updateSimulationSensors();
  }

  /** Mirrors the master's motion onto the follower and updates the ball switch. */
  private void updateSimulationSensors() {
    mFollowerSimulation.setSupplyVoltage(RobotController.getBatteryVoltage());
    mFollowerSimulation.setRawRotorPosition(mMotorSimulation.getRotorPositionRotations());
    mFollowerSimulation.setRotorVelocity(mMotorSimulation.getRotorVelocityRps());
    mSwitchSimulation.setValue(SmartDashboard.getBoolean(SimulationKeyConstants.kShooterLoadedKey, false));
  }

  /** Battery current drawn by the simulated flywheel, in amps. */
  public double getSimulationCurrentDraw() {
    return mMotorSimulation != null ? mMotorSimulation.getSupplyCurrentAmps() : 0;
  }
}
