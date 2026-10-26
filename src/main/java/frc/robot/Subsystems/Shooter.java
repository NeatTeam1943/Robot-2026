// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.robot.Constants.SimulationConstants.ShooterSimulationConstants;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.lib.sim.mechanisms.SimpleMotorSimulation;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.math.system.plant.DCMotor;
import com.ctre.phoenix6.sim.ChassisReference;
import frc.lib.io.MotorIOTalonFX;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.RobotMap;
import frc.robot.Constants.RobotMode;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.MathConstants;
import frc.robot.Constants.ShooterConstants;
import frc.lib.io.SwitchIO;

public class Shooter extends SubsystemBase {

  private final MotorIOTalonFX mShooterMaster;
  private final SwitchIO mBallDetectorSwitch;

  public Shooter(MotorIOTalonFX motorIO, SwitchIO ballDetectorIO) {
    mShooterMaster = motorIO;
    mBallDetectorSwitch = ballDetectorIO;
    updateIO();
  }

  public void shoot(double speed) {
    mShooterMaster.setDutyCycle(speed);
  }

  /** Closed-loop flywheel speed, with the velocity feed forward added. */
  public void setVelocityRps(double rps) {
    mShooterMaster.setVelocity(rps, ShooterConstants.VelocityConfigs.kVelocityKV * rps);
  }

  public void stopFlywheel() {
    mShooterMaster.setDutyCycle(0);
  }

  /**
   * Simulation only: a ball just left the flywheel, which slows it by this
   * fraction of its speed.
   */
  public void applySimulationBallDrag(double fraction) {
    mShooterMaster.applySimulatedSpeedLoss(fraction);
  }

  public boolean isShooterLoaded() {
    return mBallDetectorSwitch.get();
  }

  public double getCurrentRps() {
    return mShooterMaster.getVelocityRps();
  }

  public double getCurrentRpm() {
    return mShooterMaster.getVelocityRps() * MathConstants.kRpsToRpm;
  }

  /** Battery current drawn by the flywheel motors, in amps. */
  public double getSupplyCurrentAmps() {
    return mShooterMaster.getSupplyCurrentAmps();
  }

  private void updateIO() {
    mShooterMaster.update();
    mShooterMaster.log("Shooter/Motor");
    mBallDetectorSwitch.log("Shooter/BallDetector");
  }

  @Override
  public void periodic() {
    updateIO();
    Logger.recordOutput(DashboardConstants.ShooterConstants.kShooterRpsKey, getCurrentRps());
    Logger.recordOutput(DashboardConstants.ShooterConstants.kShootersRpmKey, getCurrentRpm());
  }

  public static Shooter create() {
    MotorIOTalonFX motorIO;
    SwitchIO ballDetectorIO;
    TalonFX master = new TalonFX(RobotMap.ShooterMap.kMasterMotorPort);
    TalonFX follower = new TalonFX(RobotMap.ShooterMap.kFollowerMotorPort);

    TalonFXConfiguration config = new TalonFXConfiguration();
    config.Slot0 = ShooterConstants.SlotConfigs.slot0Configs;
    config.MotorOutput = ShooterConstants.SlotConfigs.motorOutputConfigs;
    config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = ShooterConstants.VelocityConfigs.kClosedLoopRampPeriod;
    master.getConfigurator().apply(config);
    follower.setControl(new Follower(master.getDeviceID(), MotorAlignmentValue.Opposed));

    if (RobotMode.isReal()) {
      motorIO = new MotorIOTalonFX(master);
      ballDetectorIO = SwitchIO.digital(RobotMap.ShooterMap.kBallDetectorSwitchPort);
    } else {
      // Master and follower act as one motor with the follower's torque added.
      motorIO = new MotorIOTalonFX(master)
          .withSimulation(new SimpleMotorSimulation(
              DCMotor.getFalcon500(ShooterSimulationConstants.kMotorCount), 1.0,
              ShooterSimulationConstants.kInertia),
              ChassisReference.CounterClockwise_Positive)
          // The follower is mounted opposed to the master, so its direction is reversed.
          .withFollower(follower, ChassisReference.Clockwise_Positive);
      // Tick this box on the dashboard to pretend a ball is in the shooter.
      LoggedNetworkBoolean shooterLoaded = new LoggedNetworkBoolean(
          "/SmartDashboard/" + SimulationKeyConstants.kShooterLoadedKey, false);
      ballDetectorIO = SwitchIO.simulated(shooterLoaded::get);
    }
    return new Shooter(motorIO, ballDetectorIO);
  }
}
