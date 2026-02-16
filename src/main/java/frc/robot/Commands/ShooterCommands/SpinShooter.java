package frc.robot.Commands.ShooterCommands;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.controls.VelocityVoltage;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Shooter;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpinShooter {

    public static Command DutyCycleOutspeedSupllierRotation(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runOnce(() -> {
            shooter.Shoot(speedSupplier.getAsDouble());
        }, shooter);
    }

    public static Command VelocityVoltageSpeedSupplierCommand(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runOnce(() -> shooter.Shoot(new VelocityVoltage(0).withVelocity(speedSupplier.getAsDouble())),
                shooter);
    }

    public static Command EitherVelocityOrDutyCycleCommand(Shooter shooter, SpeedSupplier speedSupplier,
            SpeedSupplier velocSupplier) {
        return Commands.either(DutyCycleOutspeedSupllierRotation(shooter, speedSupplier),
                VelocityVoltageSpeedSupplierCommand(shooter, velocSupplier),
                () -> speedSupplier.getAsDouble() > ShooterConstants.Tolerance.kFeedForward);
    }
}
