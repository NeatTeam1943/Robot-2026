package frc.robot.Commands.ClimbCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Subsystems.Climber;
import frc.robot.Constants.ClimberConstants;
import frc.robot.RobotMap.ClimbMap;

public class Climb extends Command {
  private final Climber mClimber;
  private final double mWantedPosition;

  // create a new PIDController
  private final PIDController mPID = new PIDController(
      ClimberConstants.kP,
      ClimberConstants.kI,
      ClimberConstants.kD);

  /** Creates a new ClimbCommand. */
  public Climb(Climber climber, double targetPosition) {
    mClimber = climber;
    mWantedPosition = targetPosition;
    addRequirements(mClimber);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mPID.reset();
    mPID.setTolerance(ClimbMap.threshold);
    mPID.setSetpoint(mWantedPosition);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double output = mPID.calculate(mClimber.getClimberPosition());
    output = MathUtil.clamp(output, -ClimbMap.kMaxOutput, ClimbMap.kMaxOutput); // limit output to max speed
    mClimber.climb(output);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {

    mClimber.climb(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return mPID.atSetpoint();
  }
}
