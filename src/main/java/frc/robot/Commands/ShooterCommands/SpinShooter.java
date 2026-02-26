package frc.robot.Commands.ShooterCommands;

import com.ctre.phoenix6.controls.VelocityVoltage;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Subsystems.Shooter;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.Math.SpeedCalculators.SpeedByTagSupplier;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpinShooter {

    public static Command DutyCycleOutspeedSupllierRotation(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.runOnce(() -> {
            shooter.shoot(speedSupplier.getAsDouble());
        }, shooter);
    }

    public static Command VelocityVoltageSpeedSupplierCommand(Shooter shooter, SpeedSupplier speedSupplier) {
        return Commands.startEnd(() -> shooter.shoot(new VelocityVoltage(0).withVelocity(-speedSupplier.getAsDouble())), ()-> shooter.shoot(new VelocityVoltage(0)) ,
                shooter);
    }

    public static Command DesignetedVelocityToHubCommand(Shooter shooter, SpeedByTagSupplier speedByTagSupplier) {
        SmartDashboard.putNumber("Wanted RPS:", DesiredRpsToHub(speedByTagSupplier));
        SmartDashboard.putNumber("Distance from Hub:", FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
        return Commands.startEnd(() -> shooter.shoot(new VelocityVoltage(0).withVelocity(DesiredRpsToHub(speedByTagSupplier))), ()-> shooter.shoot(new VelocityVoltage(0)) ,
                shooter);
                }
        public static Command DesignetedVelocityToHubCommand(Shooter shooter, double distance) {
            return Commands.startEnd(() -> shooter.shoot(new VelocityVoltage(0).withVelocity(ShooterUtils.calculateTargetRPS(distance))), ()-> shooter.shoot(new VelocityVoltage(0)) ,
                shooter);
    }
    
    
    public static double DesiredRpsToHub(SpeedByTagSupplier speedByTagSupplier) {
        return ShooterUtils.calculateTargetRPS(FieldMath.distanceToHub(speedByTagSupplier.getRobotPose()));
    }
}
