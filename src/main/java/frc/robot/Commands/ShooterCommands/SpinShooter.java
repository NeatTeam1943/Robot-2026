package frc.robot.Commands.ShooterCommands;

import com.ctre.phoenix6.controls.VelocityVoltage;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.Shooter;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpinShooter {

    public static Command dutyCycleOutspeedSupplierRotation(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runEnd(() -> {
            shooter.shoot(speedSupplier.getAsDouble());
        }, () -> shooter.shoot(new VelocityVoltage(0)),
                shooter);
    }

    public static Command velocityVoltageSpeedSupplierCommand(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runEnd(() -> shooter.shoot(new VelocityVoltage(0).withVelocity(speedSupplier.getAsDouble())),
                () -> shooter.shoot(new VelocityVoltage(0)),
                shooter);
    }

    public static Command designatedVelocityToHubCommand(Shooter shooter, SpeedByTagSupplier speedByTagSupplier) {
        return Commands.runEnd(
                () -> {
                    double distance = FieldMath.distanceToHub(speedByTagSupplier.getRobotPose());
                    double rps = ShooterUtils.calculateTargetRPS(distance);
                    SmartDashboard.putNumber("Distance from Hub:", distance);
                    SmartDashboard.putNumber("Wanted RPS:", rps);
                    shooter.shoot(new VelocityVoltage(0).withVelocity(rps));
                },
                () -> shooter.shoot(new VelocityVoltage(0)),
                shooter);
    }

    public static Command designatedVelocityToHubCommand(Shooter shooter, double distance) {
        return Commands.startEnd(
                () -> shooter.shoot(new VelocityVoltage(0).withVelocity(ShooterUtils.calculateTargetRPS(distance))),
                () -> shooter.shoot(new VelocityVoltage(0)),
                shooter);
    }

    public static double desiredRpsToHub(SpeedByTagSupplier speedByTagSupplier) {
        return ShooterUtils.calculateTargetRPS(FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
    }
}
