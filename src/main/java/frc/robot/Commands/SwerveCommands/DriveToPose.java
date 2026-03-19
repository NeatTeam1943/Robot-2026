package frc.robot.Commands.SwerveCommands;

import java.util.Set;

import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Utils.Math.Field.FieldUtils;

public final class DriveToPose {
    private DriveToPose() {
    }

    public static Command create(Swerve swerve, Pose2d pose) {
        return Commands.defer(
                () -> Swerve.pathFindingCommand(
                        FieldUtils.getAllianceRelative(pose),
                        new PathConstraints(
                                SwerveConstants.AutoConstants.kMaxSpeedMetersPerSecond,
                                SwerveConstants.AutoConstants.kMaxAccelerationMetersPerSecondSquared,
                                SwerveConstants.AutoConstants.kMaxAngularSpeedRadiansPerSecond,
                                SwerveConstants.AutoConstants.kMaxAngularSpeedRadiansPerSecondSquared)),
                Set.of(swerve));
    }
}
