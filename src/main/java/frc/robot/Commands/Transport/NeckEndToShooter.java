// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Transport;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.NeckTransportConstants;
import frc.robot.Subsystems.NeckTransporter;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class NeckEndToShooter extends Command {
  /** Creates a new EndNeckToShooter. */
  private NeckTransporter mNeckTransporter;
  private int mWantedBalls;

  /** wanted balls < 0  = infinte balls. */
  public NeckEndToShooter(NeckTransporter neckTransporter , int wantedBalls) {
    // Use addRequirements() here to declare subsystem dependencies.
    mWantedBalls = wantedBalls;
    mNeckTransporter = neckTransporter;

    addRequirements(mNeckTransporter);
  }

  // Called when the command is initially scheduled.
  private int ballCount;
  private boolean mLastSwitchState;

  @Override
  public void initialize() {
    mNeckTransporter.transport(0);
    ballCount = 0;
    mLastSwitchState = false;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    boolean currentSwitchState = mNeckTransporter.isBallInEntranceToShooter();
    if (currentSwitchState && !mLastSwitchState) {
      ballCount++;
    }
    mLastSwitchState = currentSwitchState;
    mNeckTransporter.transport(NeckTransportConstants.kSpeedForShooter);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mNeckTransporter.transport(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return ballCount >= mWantedBalls && mWantedBalls > 0;
  }
}
