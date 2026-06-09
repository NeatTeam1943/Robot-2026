// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.IntakeCommands;

import java.security.PrivateKey;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Subsystems.intake.Intake;
import frc.robot.Subsystems.intake.IntakeAxis;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class RotateIntakeToPositionWithOutTake extends Command {
  
  private IntakeAxis mIntakeAxis;
  private Intake mIntake;
  private double mPosition;

  public RotateIntakeToPositionWithOutTake(IntakeAxis intakeAxis, Intake intake, double position) {
    addRequirements(intakeAxis, intake);
    mIntakeAxis = intakeAxis;
    mIntake = intake;
    mPosition = position;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    mIntake.intake(0);
    mIntakeAxis.moveIntake(0);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    mIntakeAxis.setTargetPosition(mPosition);
    mIntake.intake(IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kOuttakeForAxisSpeed);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mIntakeAxis.stopAxis();
    mIntake.intake(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return mIntakeAxis.getIntakeAxisPosition() == mPosition;
  }
}
