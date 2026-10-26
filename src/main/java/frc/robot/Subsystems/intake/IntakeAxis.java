// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

import frc.lib.sim.mechanisms.SingleJointedArmSimulation;
import frc.lib.io.SwitchIOSim;
import frc.lib.io.SwitchIODigital;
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
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.IntakeAxisSimulationConstants;
import frc.robot.Constants.SimulationConstants.IntakeRollerSimulationConstants;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOInputsAutoLogged;
import frc.lib.io.SwitchIO;
import frc.lib.io.SwitchIOInputsAutoLogged;
import frc.robot.Utils.Simulation.FuelSimulation.Collider;
import frc.lib.sim.SubmodelPose;
import frc.lib.sim.SubmodelPose.Axis;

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
  public double getSimulationAngleRadians() {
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
  /**
   * The point the arm swings about, including any live change made on the
   * dashboard.
   */
  public Translation3d getSimulationPivot() {
    return SubmodelPose.getLivePivot("Intake", IntakeAxisSimulationConstants.kPivot);
  }

  public Pose3d getSimulationComponentPose() {
    return SubmodelPose.rotating("Intake", IntakeAxisSimulationConstants.kZeroedPosition,
        IntakeAxisSimulationConstants.kPivot, Axis.Y, getSimulationAngleRadians());
  }

  /**
   * The intake frame (and the roller on its end) as a box that fuel bounces off,
   * from the robot model's
   * measurements. It is turned about the arm's pivot by the same angle the 3D
   * model is drawn at, and is
   * re-read every loop, so it always sits where the drawn intake is.
   */
  public Collider getSimulationCollider() {
    Translation3d pivot = getSimulationPivot();
    Rotation3d swing = new Rotation3d(0, getSimulationAngleRadians(), 0);
    double direction = FuelSimulationConstants.kIntakeDirectionRadians;
    double sideMiddle = FuelSimulationConstants.kIntakeCenterSideMeters;
    double[] forwards = { FuelSimulationConstants.kIntakeBackMeters, FuelSimulationConstants.kIntakeFrontMeters };
    double[] sides = { sideMiddle - FuelSimulationConstants.kIntakeHalfWidthMeters,
        sideMiddle + FuelSimulationConstants.kIntakeHalfWidthMeters };
    double[] heights = { FuelSimulationConstants.kIntakeBottomMeters, FuelSimulationConstants.kIntakeHeightMeters };
    double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE, minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
    double minZ = Double.MAX_VALUE, maxZ = -Double.MAX_VALUE;
    for (double forward : forwards) {
      for (double side : sides) {
        for (double height : heights) {
          // The corner in the robot frame (the intake's own forward/sideways turned by
          // its direction),
          // then carried round by the arm's swing.
          Translation3d corner = new Translation3d(
              forward * Math.cos(direction) - side * Math.sin(direction),
              forward * Math.sin(direction) + side * Math.cos(direction), height);
          Translation3d moved = pivot.plus(corner.minus(pivot).rotateBy(swing));
          minX = Math.min(minX, moved.getX());
          maxX = Math.max(maxX, moved.getX());
          minY = Math.min(minY, moved.getY());
          maxY = Math.max(maxY, moved.getY());
          minZ = Math.min(minZ, moved.getZ());
          maxZ = Math.max(maxZ, moved.getZ());
        }
      }
    }
    return new Collider((minX + maxX) / 2, (minY + maxY) / 2, (maxX - minX) / 2, (maxY - minY) / 2, 0, minZ, maxZ);
  }

  /**
   * Where the roller's axle is in the robot frame, carried round by the arm like
   * the drawn model.
   */
  public Translation3d getSimulationRollerPosition() {
    Translation3d pivot = getSimulationPivot();
    Translation3d roller = SubmodelPose.getLivePivot("IntakeRoller",
        IntakeRollerSimulationConstants.kPivot);
    return pivot.plus(roller.minus(pivot).rotateBy(new Rotation3d(0, getSimulationAngleRadians(), 0)));
  }

  public static IntakeAxis create() {
    MotorIO motorIO = MotorIO.kNone;
    SwitchIO foldedSwitchIO = SwitchIO.kNone;
    if (!RobotMode.isReplay()) {
      TalonFX motor = new TalonFX(RobotMap.IntakeMap.intakeAxis.kAxisPort);
      NeutralModeUtils.setBrake(motor);
      motor.getConfigurator()
          .apply(IntakeConstants.IntakeAxisConstants.AxisMotorSlotConfigs.SlotConfigs.slot0Configs);
      motor.getConfigurator().apply(RobotMap.IntakeMap.intakeAxis.kIntakeAxisMotorFeedbackConfigs);

      if (RobotMode.isReal()) {
        motorIO = new MotorIOTalonFX(motor);
        foldedSwitchIO = new SwitchIODigital(RobotMap.IntakeMap.intakeAxis.kMagnetSwitchPort);
      } else {
        MotorIOTalonFX simMotor = new MotorIOTalonFX(motor).withSimulation(
            new SingleJointedArmSimulation(DCMotor.getFalcon500(1), IntakeAxisSimulationConstants.kGearRatio,
                IntakeAxisSimulationConstants.kInertia,
                IntakeAxisSimulationConstants.kMinimumAngleRadians,
                IntakeAxisSimulationConstants.kMaximumAngleRadians,
                IntakeAxisSimulationConstants.kMaximumAngleRadians),
            ChassisReference.CounterClockwise_Positive);
        motorIO = simMotor;
        // The magnet switch is active-low: it reads false when the intake is folded.
        foldedSwitchIO = new SwitchIOSim(
            () -> simMotor.getPositionRadians() < -IntakeAxisSimulationConstants.kHomeToleranceRadians);
      }
    }
    return new IntakeAxis(motorIO, foldedSwitchIO);
  }
}
