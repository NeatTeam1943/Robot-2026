package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Subsystems.Intake;

public class IntakeRotaiton {

    public static Command resetIntakeAxis(Intake intake) {

        return Commands.run(() -> intake.rotateIntake(-IntakeConstants.IntakeAxisConstnats.IntakeAxisSpeeds.kIntakeRotationSpeed)).until(intake::isAtAxisZeroPoint);
    }

    public static Command rotateIntakeToPosition(Intake intake , double position) {
        return Commands.run(() -> intake.rotateIntake(position), intake);
    }
}
