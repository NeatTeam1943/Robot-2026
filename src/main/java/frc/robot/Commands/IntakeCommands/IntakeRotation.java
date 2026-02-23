package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Subsystems.intake.IntakeAxis;

public class IntakeRotation {

    public static Command foldIntakeAxis(IntakeAxis intake) {
        return Commands.run(() -> intake.foldIntake(IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeFoldSpeed / 10)).until(intake::isFolded);
    }

    public static Command rotateIntakeToPosition(IntakeAxis intake , double position) {
        return Commands.run(() -> intake.setTargetPosition(position), intake);
    }
}
