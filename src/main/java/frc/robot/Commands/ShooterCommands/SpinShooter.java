package frc.robot.Commands.ShooterCommands;

import java.util.function.Supplier;

import com.ctre.phoenix6.controls.VelocityVoltage;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Utils.FieldMath;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;
import frc.robot.Utils.ShooterUtils.SpeedCalculators.SpeedByTagSupplier;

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

    public static Command DesignetedVelocityToHubCommand(Shooter shooter, SpeedByTagSupplier speedByTagSupplier) {
        return VelocityVoltageSpeedSupplierCommand(shooter, () -> desiredRpsToHub(speedByTagSupplier));
    }
    
    public static double desiredRpsToHub(SpeedByTagSupplier speedByTagSupplier) {
        return ShooterUtils.calculateTargetRPS(FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
    }
}
