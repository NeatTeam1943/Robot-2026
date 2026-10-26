// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.lib.io.SwitchIODigital;
import frc.robot.Constants.SimulationConstants.ShooterSimulationConstants;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.lib.sim.mechanisms.SimpleMotorSimulation;
import frc.lib.io.SwitchIOSim;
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

  /**
   * Simulation only: a ball just left the flywheel, which slows it by this
   * fraction of its speed.
   */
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

  public static Shooter create() {
    MotorIO motorIO = MotorIO.kNone;
    SwitchIO ballDetectorIO = SwitchIO.kNone;
    if (!RobotMode.isReplay()) {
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
        ballDetectorIO = new SwitchIODigital(RobotMap.ShooterMap.kBallDetectorSwitchPort);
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
        ballDetectorIO = new SwitchIOSim(shooterLoaded::get);
      }
    }
    return new Shooter(motorIO, ballDetectorIO);
  }
}
