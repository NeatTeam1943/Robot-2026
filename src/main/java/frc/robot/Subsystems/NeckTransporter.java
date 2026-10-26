// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.robot.Constants.SimulationConstants.RollerSimulationConstants;
import java.util.function.BooleanSupplier;
import frc.lib.sim.mechanisms.SimpleMotorSimulation;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.lib.io.MotorIOSparkMax;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.RobotMap;
import frc.robot.Constants.RobotMode;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.lib.io.SwitchIO;

public class NeckTransporter extends SubsystemBase {

  private final MotorIOSparkMax mMotor;
  private final SwitchIO mBallInEntranceToShooterSwitch;

  public NeckTransporter(MotorIOSparkMax motorIO, SwitchIO ballSwitchIO) {
    mMotor = motorIO;
    mBallInEntranceToShooterSwitch = ballSwitchIO;
    updateIO();
  }

  public void transport(double speed) {
    mMotor.setDutyCycle(speed);
  }

  public boolean isBallInEntranceToShooter() {
    return mBallInEntranceToShooterSwitch.get();
  }

  private void updateIO() {
    mMotor.update();
    mMotor.log("Neck/Motor");
    mBallInEntranceToShooterSwitch.log("Neck/BallSwitch");
  }

  @Override
  public void periodic() {
    updateIO();
  }

  /** True while the neck is driving balls toward the shooter. */
  public boolean isSimulationFeedingShooter() {
    return mMotor.getAppliedVolts() / SimulationConstants.kNominalVoltage
        < FuelSimulationConstants.kFeedOutputThreshold;
  }

  /** Battery current drawn by the neck roller, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotor.getSupplyCurrentAmps();
  }

  public static NeckTransporter create(BooleanSupplier simulatedBallAtEntrance) {
    MotorIOSparkMax motorIO;
    SwitchIO ballSwitchIO;
    SparkMax motor = new SparkMax(RobotMap.NeckTransportMap.kMotorPort, MotorType.kBrushless);
    NeutralModeUtils.setBrake(motor);
    if (RobotMode.isReal()) {
      motorIO = new MotorIOSparkMax(motor);
      ballSwitchIO = SwitchIO.digital(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
    } else {
      motorIO = new MotorIOSparkMax(motor).withSimulation(DCMotor.getNEO(1),
          new SimpleMotorSimulation(DCMotor.getNEO(1), RollerSimulationConstants.kGearRatio,
              RollerSimulationConstants.kInertia));
      ballSwitchIO = SwitchIO.simulated(simulatedBallAtEntrance);
    }
    return new NeckTransporter(motorIO, ballSwitchIO);
  }
}
