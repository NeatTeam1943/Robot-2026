// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Tranport;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.NeckTransportConstants;
import frc.robot.Subsystems.NeckTransporter;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class NeckEndToShooter extends Command {
  /** Creates a new EndNeckToShooter. */
  private NeckTransporter mNeckTransporter;
  int i = 0;

  public NeckEndToShooter(NeckTransporter neckTransporter) {
    // Use addRequirements() here to declare subsystem dependencies.
    mNeckTransporter = neckTransporter;

    addRequirements(mNeckTransporter);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
      mNeckTransporter.transport(NeckTransportConstants.kSpeedForShooter);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if (i>=25)
      return true;
    i++;
    return false;
    // no idea what to do here
  }
}
