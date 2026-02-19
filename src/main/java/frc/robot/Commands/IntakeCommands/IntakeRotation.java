package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class IntakeRotation {

    public static Command foldIntakeAxis(IntakeAxis intake) {
        return Commands
                .run(() -> intake.foldIntake(IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeFoldSpeed))
                .until(intake::isFolded);
    }

    public static Command rotateIntakeToPosition(IntakeAxis intake, double position) {
        return Commands.run(() -> intake.setTargetPosition(position), intake);
    }

    public static Command rotateIntake(IntakeAxis intake, SpeedSupplier speedSupplier) {
        return Commands.run(() -> intake.foldIntake(speedSupplier.getAsDouble()), intake);
    }
}
