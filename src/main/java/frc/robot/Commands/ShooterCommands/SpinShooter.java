package frc.robot.Commands.ShooterCommands;

import com.ctre.phoenix6.controls.VelocityVoltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Shooter;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;

public class SpinShooter {

    public static Command dutyCycleOutspeedSupllierRotation(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.run(() -> {
            shooter.shoot(speedSupplier.getAsDouble());
        }, shooter);
    }

    public static Command velocityVoltageSpeedSupplierCommand(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.run(
                () -> shooter.shoot(new VelocityVoltage(0).withVelocity(speedSupplier.getAsDouble())),
                shooter).finallyDo(() -> shooter.shoot(new VelocityVoltage(0)));
    }

    public static Command designetedVelocityToHubCommand(Shooter shooter, SpeedByTagSupplier speedByTagSupplier) {
        SmartDashboard.putNumber("Wanted RPS:", desiredRpsToHub(speedByTagSupplier));
        SmartDashboard.putNumber("Distance from Hub:", FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
        return Commands.run(
                () -> shooter.shoot(new VelocityVoltage(0).withVelocity(desiredRpsToHub(speedByTagSupplier))),
                shooter).finallyDo(() -> shooter.shoot(new VelocityVoltage(0)));
    }

    public static Command designetedVelocityToHubCommand(Shooter shooter, double distance) {
        return Commands.run(
                () -> shooter.shoot(new VelocityVoltage(0).withVelocity(ShooterUtils.calculateTargetRPS(distance))),
                shooter).finallyDo(() -> shooter.shoot(new VelocityVoltage(0)));
    }

    public static double desiredRpsToHub(SpeedByTagSupplier speedByTagSupplier) {
        return ShooterUtils.calculateTargetRPS(FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
    }
}
