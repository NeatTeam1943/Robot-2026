package frc.robot.Commands.IntakeCommands;

import frc.robot.Subsystems.intake.Intake;

public class IntakeCommandByConstant extends IntakeCommand {

    public IntakeCommandByConstant(double speed, Intake intake) {
        super(intake, ()-> speed);
    }
}
