// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.IntakeCommands;
import frc.robot.Constants.IntakeConstants;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Intake.Intake;
import jdk.incubator.vector.VectorOperators.Test;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class IntakeCommands extends Command {
  /** Creates a new IntakeCommands. */
  private boolean mIsIstake;
  private Intake mIntake;
  public IntakeCommands(boolean isIntake,Intake intake) {
    // Use addRequirements() here to declare subsystem dependencies.
    mIsIstake = isIntake;
    mIntake = intake;

    addRequirements(mIntake);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mIntake.move(0, mIsIstake);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mIntake.move(IntakeConstants.test.kIntakeSpeed, mIsIstake);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
