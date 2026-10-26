// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.lib.sim.mechanisms.SingleJointedArmSimulation;
import edu.wpi.first.math.system.plant.DCMotor;
import com.ctre.phoenix6.sim.ChassisReference;
import frc.lib.io.MotorIOTalonFX;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.RobotMap;
import frc.robot.Constants.RobotMode;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.SimulationConstants.ClimberSimulationConstants;
import frc.lib.io.SwitchIO;

public class Climber extends SubsystemBase {

  private final MotorIOTalonFX mMotorIO;
  private final SwitchIO mLimitSwitchIO;

  /** Creates a new Climb. */
  public Climber(MotorIOTalonFX motorIO, SwitchIO limitSwitchIO) {
    mMotorIO = motorIO;
    mLimitSwitchIO = limitSwitchIO;
    resetClimberPosition();
    updateIO();
  }

  public void climb(double speed) {
    mMotorIO.setDutyCycle(speed);
  }

  public double getClimberPosition() {
    return mMotorIO.getRotorPositionRotations();
  }

  public void resetClimberPosition() {
    mMotorIO.setPosition(0);
  }

  public boolean getClimberLimitSwitch() {
    return mLimitSwitchIO.get();
  }

  private void updateIO() {
    mMotorIO.update();
    mMotorIO.log("Climber/Motor");
    mLimitSwitchIO.log("Climber/LimitSwitch");
  }

  @Override
  public void periodic() {
    updateIO();
    Logger.recordOutput(DashboardConstants.ClimberConstans.kClimberPositionKey, getClimberPosition());
  }

  /* ---------------------------- Simulation ---------------------------- */

  /** Battery current drawn by the climber motor, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorIO.getSupplyCurrentAmps();
  }

  /** Robot-relative pose: the climber model raised by how far it has opened. */
  public Pose3d getSimulationComponentPose() {
    double openedFraction = getClimberPosition() / ClimberConstants.kOpenedRotations;
    return new Pose3d(0, 0, openedFraction * ClimberSimulationConstants.kTravelMeters, new Rotation3d());
  }

  public static Climber create() {
    MotorIOTalonFX motorIO;
    SwitchIO limitSwitchIO;
    TalonFX motor = new TalonFX(RobotMap.ClimbMap.kMotorPort);
    NeutralModeUtils.setBrake(motor);

    if (RobotMode.isReal()) {
      motorIO = new MotorIOTalonFX(motor);
      limitSwitchIO = SwitchIO.digital(RobotMap.ClimbMap.kSwitchPort);
    } else {
      MotorIOTalonFX simMotor = new MotorIOTalonFX(motor).withSimulation(
          new SingleJointedArmSimulation(DCMotor.getFalcon500(1), ClimberSimulationConstants.kGearRatio,
              ClimberSimulationConstants.kInertia, ClimberSimulationConstants.kMinimumAngleRadians,
              ClimberSimulationConstants.kMaximumAngleRadians,
              ClimberSimulationConstants.kMinimumAngleRadians),
          ChassisReference.CounterClockwise_Positive);
      motorIO = simMotor;
      // The limit switch is pressed whenever the climber is (nearly) fully closed.
      limitSwitchIO = SwitchIO.simulated(() -> simMotor
          .getRotorPositionRotations() <= ClimberSimulationConstants.kHomeToleranceRotations);
    }
    return new Climber(motorIO, limitSwitchIO);
  }
}
