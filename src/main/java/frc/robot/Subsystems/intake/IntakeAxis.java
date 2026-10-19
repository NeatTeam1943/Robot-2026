// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.IntakeAxisSimulationConstants;
import frc.robot.Constants.SimulationConstants.SwerveSimulationConstants;
import frc.robot.IO.MotorIO;
import frc.robot.IO.MotorIOInputsAutoLogged;
import frc.robot.IO.SwitchIO;
import frc.robot.IO.SwitchIOInputsAutoLogged;
import frc.robot.Utils.Simulation.FuelSimulation.Collider;
import frc.robot.Utils.Simulation.SubmodelPose;
import frc.robot.Utils.Simulation.SubmodelPose.Axis;

public class IntakeAxis extends SubsystemBase {

  private final MotorIO mAxisMotorIO;
  private final SwitchIO mFoldedMagnetSwitchIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();
  private final SwitchIOInputsAutoLogged mSwitchInputs = new SwitchIOInputsAutoLogged();

  boolean wasFolded = false;

  public IntakeAxis(MotorIO axisMotorIO, SwitchIO foldedMagnetSwitchIO) {
    mAxisMotorIO = axisMotorIO;
    mFoldedMagnetSwitchIO = foldedMagnetSwitchIO;
    updateInputs();
  }

  public void moveIntake(double speed) {
    mAxisMotorIO.setDutyCycle(speed);
  }

  public void setTargetPosition(double position) {
    mAxisMotorIO.setMotionMagicPosition(position);
  }

  public void stopAxis() {
    mAxisMotorIO.setDutyCycle(0);
  }

  public boolean isExtended() {
    return Math.abs(getIntakeAxisPosition()) >= IntakeConstants.IntakeAxisConstants.kExtendedAngle;
  }

  private void setAxisEncoderValue(double position) {
    mAxisMotorIO.setPosition(position);
  }

  private void resetAxisEncoder() {
    setAxisEncoderValue(0);
  }

  public double getIntakeAxisPosition() {
    return mMotorInputs.positionRotations;
  }

  public boolean isFolded() {
    return !mSwitchInputs.value;
  }

  private void updateInputs() {
    mAxisMotorIO.updateInputs(mMotorInputs);
    mFoldedMagnetSwitchIO.updateInputs(mSwitchInputs);
    Logger.processInputs("IntakeAxis/Motor", mMotorInputs);
    Logger.processInputs("IntakeAxis/FoldedSwitch", mSwitchInputs);
  }

  @Override
  public void periodic() {
    updateInputs();
    if (isFolded() && !wasFolded) {
      resetAxisEncoder();
      wasFolded = true;
    } else if (!isFolded()) {
      wasFolded = false;
    }
    Logger.recordOutput(DashboardConstants.IntakeConstants.kintakeencoder, getIntakeAxisPosition());
  }

  /* ---------------------------- Simulation ---------------------------- */

  /** The arm angle in radians (0 is folded in, negative is out). */
  private double getSimulationAngleRadians() {
    return mMotorInputs.rotorPositionRotations / IntakeAxisSimulationConstants.kGearRatio * 2 * Math.PI;
  }

  /** True when the arm is folded out far enough to pick up fuel. */
  public boolean isSimulationExtended() {
    return getSimulationAngleRadians() < FuelSimulationConstants.kIntakeExtendedAngleRadians;
  }

  /** Battery current drawn by the intake arm motor, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }

  /**
   * Pose of the intake model: it swings about its pivot. See {@link SubmodelPose}
   * to tune where.
   */
  public Pose3d getSimulationComponentPose() {
    return SubmodelPose.rotating("Intake", IntakeAxisSimulationConstants.kZeroedPosition,
        IntakeAxisSimulationConstants.kPivot, Axis.Y, getSimulationAngleRadians());
  }

  /**
   * The intake arm, when it is out, as a bar across the end of the intake mouth that fuel
   * bounces off. Null while the arm is folded away. Fuel the rollers can reach is picked up
   * before it touches the bar.
   */
  public Collider getSimulationCollider() {
    if (!isSimulationExtended()) {
      return null;
    }
    double direction = FuelSimulationConstants.kIntakeDirectionRadians;
    double halfLength = SwerveSimulationConstants.kCollisionLengthMeters / 2;
    double halfWidth = SwerveSimulationConstants.kCollisionWidthMeters / 2;
    double halfDepth = Math.abs(Math.cos(direction)) * halfLength + Math.abs(Math.sin(direction)) * halfWidth;
    double mouthWidth = Math.abs(Math.cos(direction)) * halfWidth + Math.abs(Math.sin(direction)) * halfLength;
    // A ball touching the bar still has its center inside the pickup depth, so it can be picked up.
    double barHalfThickness = FuelSimulationConstants.kIntakeBarHalfThicknessMeters;
    double barDistance = halfDepth + FuelSimulationConstants.kIntakeDepthMeters
        + FuelSimulationConstants.kRadiusMeters - 0.01 + barHalfThickness;
    return new Collider(barDistance * Math.cos(direction), barDistance * Math.sin(direction), barHalfThickness,
        mouthWidth, direction, 0, FuelSimulationConstants.kIntakeBarHeightMeters);
  }
}
