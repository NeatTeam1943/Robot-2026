package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Subsystems.intake.IntakeAxis;

public class IntakeRotaiton {

    public static Command foldIntakeAxis(IntakeAxis intake) {
        return Commands.run(() -> intake.foldIntake(IntakeConstants.IntakeAxisConstnats.IntakeAxisSpeeds.kIntakeFoldSpeed)).until(intake::isFolded);
    }

    public static Command rotateIntakeToPosition(IntakeAxis intake , double position) {
        return Commands.run(() -> intake.changeIntakeAxisPosition(position), intake);
    }
}
