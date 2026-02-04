package frc.robot.Commands.TurretCommands;

import java.util.function.Supplier;

import com.fasterxml.jackson.core.ErrorReportConfiguration;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Utils.LimelightHelpers;
import frc.robot.RobotMap;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.TurretSubsystem.Turret;
import frc.robot.Subsystems.TurretSubsystem.TurretConstants;

public class Rotate {

    private static PIDController xyPID;
    private static Supplier<Translation2d> delta2d;

    static {
        xyPID = new PIDController(RotationConstnats.kXyP, RotationConstnats.kXyI, RotationConstnats.kXyD);

        xyPID.setTolerance(RotationConstnats.kXyAngleThreshold);
    }

    public static Command xYBasedRotation(Turret turret, Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
        return Commands.runOnce(() -> {
            double targetAngle = getTargetAngle(targetPose, PoseEstimateSupllier).getAngle().getDegrees();
            double currentAngle = getFieldRelativeTurretAngle(turret, PoseEstimateSupllier);
            double error = targetAngle - currentAngle;

            turret.rotateTurret(xyPID.atSetpoint() ? 0 : xyPID.calculate(error));

        }, turret);
    }

    private static Translation2d getTargetAngle(Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
        return targetPose.minus(PoseEstimateSupllier.get().getEstimatedPosition().getTranslation());
    }

    private static double getFieldRelativeTurretAngle(Turret turret,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
        return (turret.getPosition()
                + PoseEstimateSupllier.get().getEstimatedPosition().getRotation().getDegrees())
                % TurretConstants.Encoder.EncoderValuePerRotation;
    }

    public static Command joyStickRotaiton(CommandXboxController controlelr, Turret turret) {
        return Commands.runOnce(() -> turret.rotateTurret(controlelr.getLeftX()), turret);
    }

    public static Command joyStickOrXyRotationEitherCommand(CommandXboxController controller, Turret turret,
            Translation2d targetPose,
            Supplier<SwerveDrivePoseEstimator> PoseEstimateSupllier) {
        return Commands.either(joyStickRotaiton(controller, turret),
                xYBasedRotation(turret, targetPose, PoseEstimateSupllier),
                () -> Math.abs(controller.getLeftX()) > RobotMap.ControllerMap.kStickDeadband);
    }
}
