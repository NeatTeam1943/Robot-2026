package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class IntakeRotation {

    public static Command foldIntakeAxis(IntakeAxis intake) {
        return Commands
                .run(() -> intake.moveIntake(IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeFoldSpeed),
                        intake)
                .until(intake::isFolded);
    }

    public static Command rotateIntakeToPosition(IntakeAxis intake, double position) {
        return Commands.startEnd(() -> intake.setTargetPosition(position), () -> intake.stopAxis(), intake);
    }

    public static Command rotateIntake(IntakeAxis intake, SpeedSupplier speedSupplier) {
        return Commands.startEnd(() -> intake.moveIntake(speedSupplier.getAsDouble()), () -> intake.stopIntake(),
                intake);
    }
}
