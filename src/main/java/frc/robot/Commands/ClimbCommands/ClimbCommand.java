// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.ClimbCommands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Climber;
import frc.robot.Constants.ClimberConstants;
import frc.robot.RobotMap.ClimbConstants;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ClimbCommand extends Command {
  private Climber mClimb;

  /** Creates a new ClimbCommand. */
  public ClimbCommand(Climber climb) {
    mClimb = climb;
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(mClimb);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mClimb.Climb(0);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mClimb.Climb(ClimberConstants.climbSpeedConstants);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mClimb.Climb(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return mClimb.GetEncoderValue() >= ClimbConstants.maxEngelse; //dont judge the name;
  }
}
