package frc.robot.Commands.TurretCommands;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.TurretConstants;
import frc.robot.Subsystems.Turret;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class Rotate {

    public static Command rotate(Turret turret, Translation2d targetPose,
            Supplier<Translation2d> poseSupplier, DoubleSupplier gyro, CommandXboxController controller) {
        return Commands.run(() -> {
            turret.rotateTurret(controller.getLeftTriggerAxis() - controller.getRightTriggerAxis());
            double fieldRelativeTargetAngle = getFieldRelativeTargetAngle(targetPose, poseSupplier.get());
            double robotRelativeTargetAngle = getRobotRelativeTargetAngle(fieldRelativeTargetAngle, gyro.getAsDouble());
            SmartDashboard.putNumber("WantedAngle", robotRelativeTargetAngle);
            SmartDashboard.putString("EstimatedPosition", poseSupplier.get() + " ");
            // turret.setTargetAngle(robotRelativeTargetAngle);
        }, turret);
    }

    public static double getRobotRelativeTargetAngle(double fieldRelativeTargetAngle, double gyroAngle) {
        return (fieldRelativeTargetAngle - gyroAngle) % TurretConstants.FieldConstants.kDegreesInCircle;
    }

    public static double getFieldRelativeTargetAngle(Translation2d targetPose,
            Translation2d translationSupplier) {
        return targetPose.minus(translationSupplier).getAngle().getDegrees();
    }

    public static Command rotate(SpeedSupplier speedSupplier, Turret turret) {
        return Commands.run(() -> turret.rotateTurret(speedSupplier.getAsDouble()), turret);
    }

    public static Command zeroTurret(Turret turret) {
        return Commands
                .run(() -> turret.rotateTurret(TurretConstants.RotationLimitsConstants.kMinTurretRotationSpeed),
                        turret)
                .until(turret::isAtBase)
                .handleInterrupt(() -> System.out.println("Turret is at base"));
    }
}