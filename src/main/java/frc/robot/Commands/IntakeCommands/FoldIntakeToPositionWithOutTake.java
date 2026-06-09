package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Subsystems.intake.Intake;
import frc.robot.Subsystems.intake.IntakeAxis;

public class FoldIntakeToPositionWithOutTake extends Command {
  
  private IntakeAxis mIntakeAxis;
  private Intake mIntake;

  public FoldIntakeToPositionWithOutTake(IntakeAxis intakeAxis, Intake intake) {
    addRequirements(intakeAxis, intake);
    mIntakeAxis = intakeAxis;
    mIntake = intake;
  }

  @Override
  public void initialize() {
    mIntake.intake(0);
    mIntakeAxis.moveIntake(0);
  }

  @Override
  public void execute() {
    mIntakeAxis.moveIntake(-IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeFoldSpeed);;
    mIntake.intake(IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kOuttakeForAxisSpeed);
  }

  @Override
  public void end(boolean interrupted) {
    mIntakeAxis.stopAxis();
    mIntake.intake(0);
  }

  @Override
  public boolean isFinished() {
    return mIntakeAxis.isFolded();
  }
}
