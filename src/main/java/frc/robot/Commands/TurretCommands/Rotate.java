package frc.robot.Commands.TurretCommands;

import java.util.function.Supplier;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.TurretConstants;
import frc.robot.Subsystems.Turret;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class Rotate {

    public static Command positionBasedRotation(Turret turret, Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        return Commands.runOnce(() -> {
            double targetAngle = getTargetAngle(targetPose, poseEstimatorSupplier);
            double currentAngle = getFieldRelativeTurretAngle(turret, poseEstimatorSupplier);
            double error = targetAngle - currentAngle;

            turret.setTargetAngle(error);
        }, turret);
    }

    private static double getTargetAngle(Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        return targetPose.minus(poseEstimatorSupplier.get().getEstimatedPosition().getTranslation())
                .getAngle()
                .getDegrees();
    }

    private static double getFieldRelativeTurretAngle(Turret turret,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        double fieldRelativeRawTurretAngle = turret.getPositionInDegrees()
                + poseEstimatorSupplier.get().getEstimatedPosition().getRotation().getDegrees();
<<<<<<< HEAD
        return fieldRelativeRawTurretAngle % TurretConstants.Encoder.EncoderValuePerRotation;
=======
        return fieldRelativeTurretAngle % 360; // Degrees in a circle ( 0-360) we dont need to do more than one rotation
>>>>>>> 26108fc (oopsie)
    }

    public static Command rotate(SpeedSupplier speedSupplier, Turret turret) {
        return Commands.runOnce(() -> turret.rotateTurret(speedSupplier.getAsDouble()), turret);
    }

    public static Command zeroTurret(Turret turret) {
        return Commands.run(() -> turret.rotateTurret(TurretConstants.RotationLimits.kMinTurretRotationSpeed), turret)
                .until(turret::isAtBase);
    }

    public static Command speedSupplierOrXyBasedRotation(SpeedSupplier speedSupplier, Turret turret,
            Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        return Commands.either(rotate(speedSupplier, turret),
                positionBasedRotation(turret, targetPose, poseEstimatorSupplier),
                () -> Math.abs(speedSupplier.getAsDouble()) > TurretConstants.SlotConfigs.slot0configs.kS);
    }
}
