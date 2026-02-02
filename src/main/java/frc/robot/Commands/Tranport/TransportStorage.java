
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Tranport.TransportCommend;

import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.StorageTransportConstants;
import frc.robot.Subsystems.StorageTransporter;
/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class TransportStorage extends Command {
  /** Creates a new StorageTransportCommend. */

  private StorageTransporter mStorageTransport;
  public TransportStorage(SparkMax sparkMax, StorageTransporter StorageTransport) {
    // Use addRequirements() here to declare subsystem dependencies.
    mStorageTransport = StorageTransport;

    addRequirements(mStorageTransport);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mStorageTransport.transportStorage(0);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mStorageTransport.transportStorage(StorageTransportConstants.kSpeedWhileWorkingConstans);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mStorageTransport.transportStorage(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
