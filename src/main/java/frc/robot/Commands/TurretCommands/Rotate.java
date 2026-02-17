package frc.robot.Commands.TurretCommands;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotMap;
import frc.robot.Constants.TurretConstants;
import frc.robot.Subsystems.TurretSubsystem.Turret;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class Rotate {

    private static PIDController xyPID;

    static {
        xyPID = new PIDController(TurretConstants.PIDConstants.kXyP, TurretConstants.PIDConstants.kXyI,
                TurretConstants.PIDConstants.kXyD);

        xyPID.setTolerance(TurretConstants.PIDConstants.kXyAngleThreshold);
    }

    public static Command resetTurret(Turret turret) {
        return Commands.run(() -> turret.rotateTurret(TurretConstants.RotationLimits.kMinTurretRotationSpeed), turret)
                .until(turret::isAtBase);
    }

    public static Command xyBasedRotation(Turret turret, Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        return Commands.runOnce(() -> {
            double targetAngle = getTargetAngle(targetPose, poseEstimatorSupplier);
            double currentAngle = getFieldRelativeTurretAngle(turret, poseEstimatorSupplier);
            double error = targetAngle - currentAngle;
            error = ValidError(error);

            turret.rotateTurret(xyPID.atSetpoint() ? 0 : xyPID.calculate(error));

        }, turret);
    }

    private static double ValidError(double error) {
        return MathUtil.clamp(error, RobotMap.TurretMap.kMinTurretRotationdegrees,
                RobotMap.TurretMap.kMaxTurretRotationDegrees);
    }

    private static double getTargetAngle(Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        double targetAngle = targetPose.minus(poseEstimatorSupplier.get().getEstimatedPosition().getTranslation())
                .getAngle()
                .getDegrees();
        return targetAngle;
    }

    private static double getFieldRelativeTurretAngle(Turret turret,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        double fieldRelativeTurretAngle = turret.getPosition()
                + poseEstimatorSupplier.get().getEstimatedPosition().getRotation().getDegrees();
        return fieldRelativeTurretAngle % TurretConstants.Encoder.EncoderValuePerRotation;
    }

    public static Command doubleSupplierRotation(SpeedSupplier speedSupplier, Turret turret) {
        return Commands.runOnce(() -> turret.rotateTurret(speedSupplier.getAsDouble()), turret);
    }

    public static Command speedSupplierOrXyBasedRotation(SpeedSupplier speedSupplier, Turret turret,
            Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> poseEstimatorSupplier) {
        return Commands.either(doubleSupplierRotation(speedSupplier, turret),
                xyBasedRotation(turret, targetPose, poseEstimatorSupplier),
                () -> Math.abs(speedSupplier.getAsDouble()) > TurretConstants.SlotConfigs.kFF);
    }
}
