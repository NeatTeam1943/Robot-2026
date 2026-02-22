// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Transport;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.NeckTransportConstants;
import frc.robot.Subsystems.NeckTransporter;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class TransportToNeckEnd extends Command {
  /** Creates a new NeckTransportCommend. */
  private NeckTransporter mNeckTransporter;
  private boolean mPreviousStatus;
  private boolean mCurrentStatus;
  private boolean mStartedWithBall;

  public TransportToNeckEnd(NeckTransporter neckTransporter) {
    // Use addRequirements() here to declare subsystem dependencies.
    mNeckTransporter = neckTransporter;

    addRequirements(mNeckTransporter);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mNeckTransporter.transport(0);
    mStartedWithBall = mNeckTransporter.isBallInEntranceToShooter();
    mPreviousStatus = mStartedWithBall;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mCurrentStatus = mNeckTransporter.isBallInEntranceToShooter();
    if (!isFinished()) {
      mNeckTransporter.transport(NeckTransportConstants.kSpeedForShooter);
    }

    mPreviousStatus = mCurrentStatus; 
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mNeckTransporter.transport(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if (mStartedWithBall)
      return true;
    return !mPreviousStatus && mCurrentStatus;
  }
}
