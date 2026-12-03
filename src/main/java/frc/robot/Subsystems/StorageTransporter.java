// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import ManagedDevices.Motors.TalonFX.ManagedTalonFXNonLinear;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;

public class StorageTransporter extends SubsystemBase {

  private TalonFX mMotor;

  public StorageTransporter() {
    mMotor = new ManagedTalonFXNonLinear(RobotMap.StorageTransportConstants.kMotorPort, "StorageTransporterMotor")
        .withSim();
  }

  public void transportStorage(double speed) {
    mMotor.set(speed);
  }
}
