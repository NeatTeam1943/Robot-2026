package frc.robot.Commands.ClimbCommands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Subsystems.Climber;

public class SequenceClimb extends SequentialCommandGroup {
    public SequenceClimb(Climber climber) {
        addCommands(
                new Climb(climber, ClimberConstants.kOpenedRotations),
                new Climb(climber, ClimberConstants.kClosedRotations));
    }
}
