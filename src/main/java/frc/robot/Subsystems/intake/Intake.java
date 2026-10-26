// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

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
import frc.robot.Constants.SimulationConstants.IntakeRollerSimulationConstants;
import frc.robot.Constants.SimulationConstants.RollerSimulationConstants;
import frc.lib.sim.SubmodelPose;
import frc.lib.sim.SubmodelPose.Axis;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOInputsAutoLogged;

public class Intake extends SubsystemBase {

  private final MotorIO mIntakeMotorIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();

  public Intake(MotorIO intakeMotorIO) {
    mIntakeMotorIO = intakeMotorIO;
  }

  public void intake(double speed) {
    mIntakeMotorIO.setDutyCycle(speed);
  }

  @Override
  public void periodic() {
    mIntakeMotorIO.updateInputs(mMotorInputs);
    Logger.processInputs("Intake/Motor", mMotorInputs);
  }

  /** True while the rollers are pulling balls in (a positive output; reversing pushes them out). */
  public boolean isRunning() {
    return mMotorInputs.appliedVolts > FuelSimulationConstants.kTransportOutputThreshold
        * SimulationConstants.kNominalVoltage;
  }

  /** Battery current drawn by the rollers, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }

  /**
   * Pose of the roller on the end of the intake arm: it spins with the roller motor and is carried
   * round as the arm swings.
   *
   * @param armAngleRadians how far the arm has swung
   * @param armPivot        the point the arm swings about
   */
  public Pose3d getSimulationRollerPose(double armAngleRadians, Translation3d armPivot) {
    double spinRadians = mMotorInputs.rotorPositionRotations / RollerSimulationConstants.kGearRatio * 2 * Math.PI;
    return SubmodelPose.spinningOnCarrier("IntakeRoller", IntakeRollerSimulationConstants.kZeroedPosition,
        IntakeRollerSimulationConstants.kPivot, Axis.Y, spinRadians, armPivot, Axis.Y, armAngleRadians);
  }

  public static Intake create() {
    MotorIO motorIO = MotorIO.kNone;
    if (!RobotMode.isReplay()) {
      TalonFX motor = new TalonFX(RobotMap.IntakeMap.intake.kMotorPort);
      NeutralModeUtils.setBrake(motor);
      MotorIOTalonFX talon = new MotorIOTalonFX(motor);
      if (RobotMode.isSim()) {
        talon.withSimulation(new SimpleMotorSimulation(DCMotor.getFalcon500(1), RollerSimulationConstants.kGearRatio,
            RollerSimulationConstants.kInertia), ChassisReference.CounterClockwise_Positive);
      }
      motorIO = talon;
    }
    return new Intake(motorIO);
  }
}
