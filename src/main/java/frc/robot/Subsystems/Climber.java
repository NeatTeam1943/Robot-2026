// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.sim.ChassisReference;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Utils.Simulation.TalonMotorSimulation;
import frc.robot.Constants.SimulationConstants.ClimberSimulationConstants;
import edu.wpi.first.wpilibj.simulation.DIOSim;


import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.Constants.ClimberConstants;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.Constants.DashboardConstants;

public class Climber extends SubsystemBase {

  /* Simulation */
  private TalonMotorSimulation mMotorSimulation;
  private DIOSim mSwitchSimulation;

  private TalonFX mMotor;
  private DigitalInput mLimitSwitch;

  /** Creates a new Climb. */
  public Climber() {

    mMotor = new TalonFX(RobotMap.ClimbMap.kMotorPort);
    NeutralModeUtils.setBrake(mMotor);
    mLimitSwitch = new DigitalInput(RobotMap.ClimbMap.kSwitchPort);
    resetClimberPosition();
    // mMotor.getConfigurator().apply(InvertedValue.Clockwise_Positive);

  
    if (RobotBase.isSimulation()) {
      initializeSimulation();
    }
  }

  public void climb(double speed) {
    mMotor.set(speed);
  }

  public double getClimberPosition() {
    return mMotor.getRotorPosition().getValueAsDouble();
  }

  public void resetClimberPosition() {
    mMotor.setPosition(0);
  }

  public boolean getClimberLimitSwitch() {
    return mLimitSwitch.get();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber(DashboardConstants.ClimberConstans.kClimberPositionKey, getClimberPosition());
  }


  /* ---------------------------- Simulation ---------------------------- */

  /** Simulates the climber motor between its fully closed and fully opened positions. */
  private void initializeSimulation() {
    mMotorSimulation = new TalonMotorSimulation(mMotor, DCMotor.getFalcon500(1),
        ClimberSimulationConstants.kGearRatio, ClimberSimulationConstants.kInertia,
        ClimberSimulationConstants.kCurrentLimitAmps,
        ClimberSimulationConstants.kMinimumAngleRadians, ClimberSimulationConstants.kMaximumAngleRadians,
        ChassisReference.CounterClockwise_Positive);
    mSwitchSimulation = new DIOSim(mLimitSwitch);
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

  /** The limit switch is pressed whenever the climber is (nearly) fully closed. */
  private void updateSimulationSwitch() {
    mSwitchSimulation.setValue(mMotorSimulation.getRotorPositionRotations()
        <= ClimberSimulationConstants.kHomeToleranceRotations);
  }

  /** Battery current drawn by the simulated climber motor, in amps. */
  public double getSimulationCurrentDraw() {
    return mMotorSimulation != null ? mMotorSimulation.getSupplyCurrentAmps() : 0;
  }

  /** Robot-relative pose: the climber model raised by how far it has opened. */
  public Pose3d getSimulationComponentPose() {
    double openedFraction = mMotorSimulation != null
        ? mMotorSimulation.getRotorPositionRotations() / ClimberConstants.kOpenedRotations
        : 0;
    return new Pose3d(0, 0, openedFraction * ClimberSimulationConstants.kTravelMeters, new Rotation3d());
  }
}
