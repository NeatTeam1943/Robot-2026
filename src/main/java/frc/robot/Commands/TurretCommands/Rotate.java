package frc.robot.Commands.TurretCommands;

import java.util.function.Supplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.TurretConstants;
import frc.robot.Subsystems.TurretSubsystem.Turret;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class Rotate {

    private static PIDController xyPID;

    static {
        xyPID = new PIDController(TurretConstants.pidConstants.kXyP, TurretConstants.pidConstants.kXyI,
                TurretConstants.pidConstants.kXyD);

        xyPID.setTolerance(TurretConstants.pidConstants.kXyAngleThreshold);
    }

    public static Command xYBasedRotation(Turret turret, Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
        return Commands.runOnce(() -> {
            double targetAngle = getTargetAngle(targetPose, PoseEstimateSupllier);
            double currentAngle = getFieldRelativeTurretAngle(turret, PoseEstimateSupllier);
            double error = targetAngle - currentAngle;

            turret.rotateTurret(xyPID.atSetpoint() ? 0 : xyPID.calculate(error));

        }, turret);
    }

    private static double getTargetAngle(Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
        return targetPose.minus(PoseEstimateSupllier.get().getEstimatedPosition().getTranslation()).getAngle()
                .getDegrees();
    }

    private static double getFieldRelativeTurretAngle(Turret turret,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
                double fieldRelativeTurretAngle = turret.getPosition()
                + PoseEstimateSupllier.get().getEstimatedPosition().getRotation().getDegrees();
        return fieldRelativeTurretAngle % TurretConstants.Encoder.EncoderValuePerRotation;
    }

    public static Command doubleSupplierRotation(SpeedSupplier speedSupplier, Turret turret) {
        return Commands.runOnce(() -> turret.rotateTurret(speedSupplier.getAsDouble()), turret);
    }

    public static Command SpeedSupplierOrXyBasedRotation(SpeedSupplier speedSupplier, Turret turret,
            Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
        return Commands.either(doubleSupplierRotation(speedSupplier, turret),
                xYBasedRotation(turret, targetPose, PoseEstimateSupllier),
                () -> Math.abs(speedSupplier.getAsDouble()) > TurretConstants.SlotConfigs.kFF);
    }
}
