package frc.robot.Commands.TurretCommands;

import java.util.function.Supplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Utils.LimelightHelpers;
import frc.robot.RobotMap;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.TurretSubsystem.Turret;
import frc.robot.Subsystems.TurretSubsystem.TurretConstants;

public class Rotation {

    private static PIDController xyPID;

    static {
        xyPID = new PIDController(RotaitonConstnats.kXyP, RotaitonConstnats.kXyI, RotaitonConstnats.kXyD);

        xyPID.setTolerance(RotaitonConstnats.kXyAngleThreshold);
    }

    public static Command xYBasedRotation(Turret turret, Translation2d targetPose, Swerve swerve) {
        Supplier<LimelightHelpers.PoseEstimate> mt1 = () -> LimelightHelpers
                .getBotPoseEstimate_wpiBlue(RobotMap.VisionMap.klimelightName);
        Supplier<Translation2d> Delta2D = () -> mt1.get().pose.getTranslation().minus(targetPose);
        return Commands.runOnce(() -> {
            double arcTan = Math.toDegrees(Delta2D.get().getAngle().getDegrees());
            double FieldRealtiveTurret = (turret.getRotation()
                    + swerve.getGyroYaw().getDegrees()) % TurretConstants.Encoder.EncoderValuePerRotation;

            turret.rotateTurret(xyPID.atSetpoint() ? 0 : -xyPID.calculate(FieldRealtiveTurret - arcTan));

        }, turret);
    }

    public static Command joyStickRotaiton(CommandXboxController controlelr, Turret turret) {
        return Commands.runOnce(() -> turret.rotateTurret(controlelr.getLeftX()), turret);
    }

    public static Command EitherCommand(CommandXboxController controllerr, Turret turret, Translation2d targetPose,
            Swerve swerve) {
        return Commands.either(joyStickRotaiton(controllerr, turret), xYBasedRotation(turret, targetPose, swerve),
                () -> Math.abs(controllerr.getLeftX()) > RotaitonConstnats.kJoystickDeadBand);
    }
}
