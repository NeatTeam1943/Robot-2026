
package frc.robot.Commands.IntakeCommands;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.intake.Intake;

public class IntakeCommand extends Command {
  
  private DoubleSupplier mSpeedSupplier;
  private Intake mIntake;

  public IntakeCommand(Intake intake, DoubleSupplier speedSupplier) {

    mSpeedSupplier = speedSupplier;
    mIntake = intake;

    addRequirements(mIntake);
  }

// Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mIntake.intake(0);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mIntake.intake(mSpeedSupplier.getAsDouble());
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mIntake.intake(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
