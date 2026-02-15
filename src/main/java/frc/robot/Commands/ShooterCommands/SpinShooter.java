package frc.robot.Commands.ShooterCommands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Shooter;

public class SpinShooter {

    public static Command speedSupllierRotation(Shooter shooter, DoubleSupplier speedSupplier) {
        return Commands.runOnce(() -> {
            shooter.velocityShoot(speedSupplier.getAsDouble());
        }, shooter);
    }

    public static Command smartDashBoaredSpeedCommand(Shooter shooter) {
        SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kSetShooterRps, 0);
        return Commands.runOnce(() -> {
            shooter.velocityShoot(SmartDashboard.getNumber(DashboardConstants.ShooterConstants.kSetShooterRps, 0));
        }, shooter);
    }

    public static Command eitherJoyStickOrDashboardCommand(Shooter shooter, DoubleSupplier speedSupplier) {
        return Commands.either(speedSupllierRotation(shooter, speedSupplier), smartDashBoaredSpeedCommand(shooter),
                () -> speedSupplier.getAsDouble() > ShooterConstants.Tolerance.kFeedForward);
    }
}
