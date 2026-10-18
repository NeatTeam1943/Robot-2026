// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.intake;

import com.ctre.phoenix6.sim.ChassisReference;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Utils.Simulation.TalonMotorSimulation;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.SwerveSimulationConstants;
import frc.robot.Constants.SimulationConstants.IntakeAxisSimulationConstants;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.Utils.Simulation.FuelSimulation.Collider;
import frc.robot.Utils.Simulation.SubmodelPose;
import frc.robot.Utils.Simulation.SubmodelPose.Axis;

import java.io.Closeable;

import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;

public class IntakeAxis extends SubsystemBase implements Closeable {

  /* Simulation */
  private TalonMotorSimulation mMotorSimulation;
  private DIOSim mSwitchSimulation;

  private TalonFX mAxisMotor;

  private DigitalInput mIntakeFoldedMagnetSwitch;

  boolean wasFolded = false;

  public IntakeAxis() {

    mAxisMotor = new TalonFX(RobotMap.IntakeMap.intakeAxis.kAxisPort);
    NeutralModeUtils.setBrake(mAxisMotor);

    mAxisMotor.getConfigurator()
        .apply(IntakeConstants.IntakeAxisConstants.AxisMotorSlotConfigs.SlotConfigs.slot0Configs);

    mAxisMotor.getConfigurator()
        .apply(RobotMap.IntakeMap.intakeAxis.kIntakeAxisMotorFeedbackConfigs);

    mIntakeFoldedMagnetSwitch = new DigitalInput(RobotMap.IntakeMap.intakeAxis.kMagnetSwitchPort);

    if (RobotBase.isSimulation()) {
      initializeSimulation();
    }
  }

  public void moveIntake(double speed) {
    mAxisMotor.set(speed);
  }

  public void setTargetPosition(double position) {
    mAxisMotor.setControl(new MotionMagicExpoDutyCycle(position));
  }

  public void stopAxis() {
    mAxisMotor.set(0);
  }

  public boolean isExtended() {
    return Math.abs(getIntakeAxisPosition()) >= IntakeConstants.IntakeAxisConstants.kExtendedAngle;
  }

  private void setAxisEncoderValue(double position) {
    mAxisMotor.setPosition(position);
  }

  private void resetAxisEncoder() {
    setAxisEncoderValue(0);
  }

  public double getIntakeAxisPosition() {
    return mAxisMotor.getPosition().getValueAsDouble();
  }

  public boolean isFolded() {
    return !mIntakeFoldedMagnetSwitch.get();
  }

  @Override
  public void periodic() {
    if (isFolded() && !wasFolded) {
      resetAxisEncoder();
      wasFolded = true;
    } else if (!isFolded()) {
      wasFolded = false;
    }
    SmartDashboard.putNumber(DashboardConstants.IntakeConstants.kintakeencoder, getIntakeAxisPosition());
    SmartDashboard.putBoolean(DashboardConstants.IntakeConstants.kMagnetPort,
        mIntakeFoldedMagnetSwitch.get());
  }

  public void close() {
    mAxisMotor.close();
    mIntakeFoldedMagnetSwitch.close();
  }

  /* ---------------------------- Simulation ---------------------------- */

  /** Simulates the intake arm between its folded and extended hard stops. */
  private void initializeSimulation() {
    mMotorSimulation = new TalonMotorSimulation(mAxisMotor, DCMotor.getFalcon500(1),
        IntakeAxisSimulationConstants.kGearRatio, IntakeAxisSimulationConstants.kInertia,
        IntakeAxisSimulationConstants.kCurrentLimitAmps,
        IntakeAxisSimulationConstants.kMinimumAngleRadians, IntakeAxisSimulationConstants.kMaximumAngleRadians,
        ChassisReference.CounterClockwise_Positive);
    mMotorSimulation.setHoldVoltage(IntakeAxisSimulationConstants.kHoldVoltage);
    mSwitchSimulation = new DIOSim(mIntakeFoldedMagnetSwitch);
    // Pivot values are published so they can be tuned live against the 3D model.
    updateSimulationSwitch();
  }

  @Override
  public void simulationPeriodic() {
    if (mMotorSimulation == null) {
      return;
    }
    mMotorSimulation.update();
    updateSimulationSwitch();
  }

  /**
   * The magnet switch is active-low: it reads false when the intake is folded.
   */
  private void updateSimulationSwitch() {
    // Existing isFolded() reads this switch as active-low.
    mSwitchSimulation
        .setValue(mMotorSimulation.getPositionRadians() < -IntakeAxisSimulationConstants.kHomeToleranceRadians);
  }

  /** True when the arm is folded out far enough to pick up fuel. */
  public boolean isSimulationExtended() {
    return mMotorSimulation != null
        && mMotorSimulation.getPositionRadians() < FuelSimulationConstants.kIntakeExtendedAngleRadians;
  }

  /** Battery current drawn by the simulated intake arm, in amps. */
  public double getSimulationCurrentDraw() {
    return mMotorSimulation != null ? mMotorSimulation.getSupplyCurrentAmps() : 0;
  }

  /**
   * Pose of the intake model: it swings about its pivot. See {@link SubmodelPose}
   * to tune where.
   */
  public Pose3d getSimulationComponentPose() {
    double angleRadians = mMotorSimulation != null ? mMotorSimulation.getPositionRadians() : 0;
    return SubmodelPose.rotating("Intake", IntakeAxisSimulationConstants.kZeroedPosition,
        IntakeAxisSimulationConstants.kPivot, Axis.Y, angleRadians);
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
