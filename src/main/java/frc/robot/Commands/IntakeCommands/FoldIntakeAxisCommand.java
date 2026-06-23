
package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants.IntakeAxisConstants;
import frc.robot.Subsystems.intake.IntakeAxis;

public class FoldIntakeAxisCommand extends Command {

  private IntakeAxis mIntake;

  public FoldIntakeAxisCommand(IntakeAxis intake) {

    mIntake = intake;

    addRequirements(mIntake);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mIntake.moveIntake(0);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mIntake.moveIntake(IntakeAxisConstants.IntakeAxisSpeeds.kIntakeFoldSpeed);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mIntake.moveIntake(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return mIntake.isFolded();
  }
}
