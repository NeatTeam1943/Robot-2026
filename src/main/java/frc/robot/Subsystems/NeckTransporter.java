// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.robot.Constants.SimulationConstants.RollerSimulationConstants;
import java.util.function.BooleanSupplier;
import frc.lib.sim.mechanisms.SimpleMotorSimulation;
import frc.lib.io.SwitchIOSim;
import frc.lib.io.SwitchIODigital;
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
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOInputsAutoLogged;
import frc.lib.io.SwitchIO;
import frc.lib.io.SwitchIOInputsAutoLogged;

public class NeckTransporter extends SubsystemBase {

  private final MotorIO mMotorIO;
  private final SwitchIO mBallSwitchIO;
  private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();
  private final SwitchIOInputsAutoLogged mBallSwitchInputs = new SwitchIOInputsAutoLogged();

  public NeckTransporter(MotorIO motorIO, SwitchIO ballSwitchIO) {
    mMotorIO = motorIO;
    mBallSwitchIO = ballSwitchIO;
    updateInputs();
  }

  public void transport(double speed) {
    mMotorIO.setDutyCycle(speed);
  }

  public boolean isBallInEntranceToShooter() {
    return mBallSwitchInputs.value;
  }

  private void updateInputs() {
    mMotorIO.updateInputs(mMotorInputs);
    mBallSwitchIO.updateInputs(mBallSwitchInputs);
    Logger.processInputs("Neck/Motor", mMotorInputs);
    Logger.processInputs("Neck/BallSwitch", mBallSwitchInputs);
  }

  @Override
  public void periodic() {
    updateInputs();
  }

  /** True while the neck is driving balls toward the shooter. */
  public boolean isSimulationFeedingShooter() {
    return mMotorInputs.appliedVolts / SimulationConstants.kNominalVoltage
        < FuelSimulationConstants.kFeedOutputThreshold;
  }

  /** Battery current drawn by the neck roller, in amps. */
  public double getSupplyCurrentAmps() {
    return mMotorInputs.supplyCurrentAmps;
  }

  public static NeckTransporter create(BooleanSupplier simulatedBallAtEntrance) {
    MotorIO motorIO = MotorIO.kNone;
    SwitchIO ballSwitchIO = SwitchIO.kNone;
    if (!RobotMode.isReplay()) {
      SparkMax motor = new SparkMax(RobotMap.NeckTransportMap.kMotorPort, MotorType.kBrushless);
      NeutralModeUtils.setBrake(motor);
      if (RobotMode.isReal()) {
        motorIO = new MotorIOSparkMax(motor);
        ballSwitchIO = new SwitchIODigital(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
      } else {
        motorIO = new MotorIOSparkMax(motor).withSimulation(DCMotor.getNEO(1),
            new SimpleMotorSimulation(DCMotor.getNEO(1), RollerSimulationConstants.kGearRatio,
                RollerSimulationConstants.kInertia));
        ballSwitchIO = new SwitchIOSim(simulatedBallAtEntrance);
      }
    }
    return new NeckTransporter(motorIO, ballSwitchIO);
  }
}
