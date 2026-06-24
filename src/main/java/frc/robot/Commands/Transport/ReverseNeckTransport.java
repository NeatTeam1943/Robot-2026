// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Transport;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.NeckTransportConstants;
import frc.robot.Subsystems.NeckTransporter;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ReverseNeckTransport extends Command {
  /** Creates a new ReverseNeckTransport. */

  private NeckTransporter mNeckTransport;
  public ReverseNeckTransport(NeckTransporter neckTransport) {
    mNeckTransport = neckTransport;
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(mNeckTransport);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mNeckTransport.transport(0);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mNeckTransport.transport(-NeckTransportConstants.kSpeedForShooter);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mNeckTransport.transport(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
