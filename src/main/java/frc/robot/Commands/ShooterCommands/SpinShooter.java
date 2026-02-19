package frc.robot.Commands.ShooterCommands;

import com.ctre.phoenix6.controls.VelocityVoltage;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.Shooter;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpinShooter {

    public static Command DutyCycleOutspeedSupllierRotation(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.run(() -> {
            shooter.shoot(speedSupplier.getAsDouble());
        }, shooter);
    }

    public static Command VelocityVoltageSpeedSupplierCommand(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.startEnd(() -> shooter.shoot(new VelocityVoltage(0).withVelocity(-speedSupplier.getAsDouble())), ()-> shooter.shoot(new VelocityVoltage(0)) ,
                shooter);
    }
}
