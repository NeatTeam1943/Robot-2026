package frc.robot.Commands.IntakeCommands;

import frc.robot.Subsystems.Intake.Intake;

public class IntakeCommandByConstant extends IntakeCommand {

    public IntakeCommandByConstant(double speed, Intake intake) {
        super(intake, ()-> speed);
    }
}
