package frc.robot.Commands.ShooterCommands;

import java.util.function.Supplier;

import com.ctre.phoenix6.controls.VelocityVoltage;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Utils.FieldMath;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;
import frc.robot.Utils.ShooterUtils.SpeedCalculators.SpeedByTagSupplier;

public class SpinShooter {

    public static Command dutyCycleOutSpeedSupplierRotation(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runEnd(() -> {
            shooter.shoot(speedSupplier.getAsDouble());
        }, () -> shooter.shoot(0.0),
                shooter);
    }

    public static Command velocityVoltageSpeedSupplierCommand(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runEnd(
                () -> shooter.shoot(new VelocityVoltage(ShooterConstants.VelocityConfigs.kStartingVelocity)
                        .withVelocity(speedSupplier.getAsDouble())),
                () -> shooter.shoot(new VelocityVoltage(ShooterConstants.VelocityConfigs.kStartingVelocity)),
                shooter);
    }

    public static Command designatedVelocityToHubCommand(Shooter shooter, SpeedByTagSupplier speedByTagSupplier) {
        return Commands.runEnd(
                () -> {
                    double distance = FieldMath.distanceToHub(speedByTagSupplier.getRobotPose());
                    double rps = ShooterUtils.calculateTargetRPS(distance);
                    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kDistanceFromHubKey, distance);
                    SmartDashboard.putNumber(DashboardConstants.ShooterConstants.kWantedRpsKey, rps);
                    shooter.shoot(
                            new VelocityVoltage(ShooterConstants.VelocityConfigs.kStartingVelocity).withVelocity(rps));
                },
                () -> shooter.shoot(new VelocityVoltage(ShooterConstants.VelocityConfigs.kStartingVelocity)),
                shooter);
    }

    public static Command designatedVelocityToHubCommand(Shooter shooter, double distance) {
        return Commands.startEnd(
                () -> shooter.shoot(new VelocityVoltage(ShooterConstants.VelocityConfigs.kStartingVelocity)
                        .withVelocity(ShooterUtils.calculateTargetRPS(distance))),
                () -> shooter.shoot(new VelocityVoltage(ShooterConstants.VelocityConfigs.kStartingVelocity)),
                shooter);
    }

    public static double desiredRpsToHub(SpeedByTagSupplier speedByTagSupplier) {
        return ShooterUtils.calculateTargetRPS(FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
    }
}
