package frc.robot.Commands.ShooterCommands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Shooter;

public class SpinShooter {

    public static Command joyStickCommand(Shooter shooter, CommandXboxController xboxController) {
        return Commands.runOnce(() -> {
            shooter.shoot(xboxController.getLeftY());
        }, shooter);
    }

    public static Command SmartDashBoaredSpeedCommand(Shooter shooter) {
        SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kSetShooterRps, 0);
        return Commands.runOnce(() -> {
            shooter.velocityShoot(SmartDashboard.getNumber(DashboardConstants.ShooterConstants.kSetShooterRps, 0));
        }, shooter);
    }

    public static Command EitherJoyStickOrDashboardCommand(Shooter shooter, CommandXboxController xboxController) {
        return Commands.either(joyStickCommand(shooter, xboxController), SmartDashBoaredSpeedCommand(shooter),
                () -> xboxController.getLeftY() > ShooterConstants.Tolerance.kFeedForward);
    }
}
