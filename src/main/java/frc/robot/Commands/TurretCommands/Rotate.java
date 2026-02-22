package frc.robot.Commands.TurretCommands;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.configs.GyroTrimConfigs;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.TurretConstants;
import frc.robot.Subsystems.Turret;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class Rotate {

    public static Command rotate(Turret turret, Translation2d targetPose,
            Supplier<Pose2d> poseSupplier, DoubleSupplier gyro) {
        return Commands.run(() -> {
            double fieldRelativeTargetAngle = getFieldRelativeTargetAngle(targetPose, poseSupplier);
            double robotRelativeTargetAngle = fieldRelativeTargetAngle - gyro.getAsDouble();
            turret.setTargetAngle(robotRelativeTargetAngle);
        }, turret);
    }

    private static double getFieldRelativeTargetAngle(Translation2d targetPose,
            Supplier<Pose2d> poseSupplier) {
        return targetPose.minus(poseSupplier.get().getTranslation())
                .getAngle()
                .getDegrees();
    }

    public static Command rotate(SpeedSupplier speedSupplier, Turret turret) {
        return Commands.run(() -> turret.rotateTurret(speedSupplier.getAsDouble()), turret);
    }

    public static Command zeroTurret(Turret turret) {
        return Commands
                .run(() -> turret.rotateTurret(TurretConstants.RotationLimitsConstants.kMinTurretRotationSpeed),
                        turret)
                .until(turret::isAtBase);
    }
}
