package frc.robot.Commands.ShooterCommands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Subsystems.Shooter;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;

public class SpinShooter {

    public static Command dutyCycleOutspeedSupllierRotation(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runEnd(
                () -> shooter.shoot(speedSupplier.getAsDouble()),
                () -> shooter.shoot(0.0),
                shooter);
    }

    public static Command velocityVoltageSpeedSupplierCommand(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runEnd(
                () -> shooter.setVelocityRps(speedSupplier.getAsDouble()),
                shooter::stopFlywheel,
                shooter);
    }

    public static Command designetedVelocityToHubCommand(Shooter shooter, SpeedByTagSupplier speedByTagSupplier) {
        return Commands.runEnd(
                () -> {
                    double distance = FieldMath.distanceToHub(speedByTagSupplier.getRobotPose());
                    double rps = ShooterUtils.calculateTargetRPS(distance);
                    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kDistanceFromHubKey, distance);
                    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kWantedRpsKey, rps);
                    shooter.setVelocityRps(rps);
                },
                shooter::stopFlywheel,
                shooter);
    }

    // public static Command designetedVelocityToHubCommand(Shooter shooter, double distance) {
    //     return Commands.runEnd(
    //             () -> {
    //                 double rps = ShooterUtils.calculateTargetRPS(distance);
    //                 if (rps <= 0) {
    //                     shooter.stopFlywheel();
    //                 } else {
    //                     shooter.setVelocityRps(rps);
    //                 }
    //             },
    //             shooter::stopFlywheel,
    //             shooter);
    // }

    public static double desiredRpsToHub(SpeedByTagSupplier speedByTagSupplier) {
        return ShooterUtils.calculateTargetRPS(FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
    }
}
