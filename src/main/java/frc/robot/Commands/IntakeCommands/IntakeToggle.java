// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.IntakeCommands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.IntakeConstants.IntakeAxisConstants;
import frc.robot.Subsystems.intake.IntakeAxis;

/** Add your docs here. */
public class IntakeToggle {

    public static Command openCloseSelection(IntakeAxis intakeAxis) {
        return Commands.either(extendCommand(intakeAxis), foldCommand(intakeAxis), intakeAxis::isFolded);
    }

    public static Command extendCommand(IntakeAxis intakeAxis) {
        return new ExtendIntakeAxisCommand(intakeAxis,
                IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeExtensionSpeed);
    }

    public static Command foldCommand(IntakeAxis intakeAxis) {
        return Commands.sequence(new FoldIntakeAxisCommand(intakeAxis), Commands
                .run(() -> intakeAxis.moveIntake(IntakeAxisConstants.IntakeAxisSpeeds.kIntakeStallSpeed), intakeAxis));
    }
}
