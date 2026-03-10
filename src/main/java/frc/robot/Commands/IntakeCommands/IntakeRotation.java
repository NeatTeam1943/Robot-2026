package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class IntakeRotation {
    public static Command rotateIntakeToPosition(IntakeAxis intake, double position) {
        return Commands.startEnd(() -> intake.setTargetPosition(position), () -> intake.stopAxis(), intake);
    }

    public static Command rotateIntake(IntakeAxis intake, SpeedSupplier speedSupplier) {
        return Commands.startEnd(() -> intake.moveIntake(speedSupplier.getAsDouble()), () -> intake.stopAxis(),
                intake);
    }

    public static Command foldIntakeAxis(IntakeAxis mIntakeAxis) {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'foldIntakeAxis'");
    }
}
