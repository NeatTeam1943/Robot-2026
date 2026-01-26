package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.Swerve.SwerveConstants;

public class AutoBuilderWrapper {
    public static void ConfigureAutoBuilder(Swerve swerve){
        AutoBuilder.configure(
                                swerve::getPose,
                                swerve::setPose,
                                swerve::getRobotRelativeSpeeds,
                                swerve::runPureVelocity,
                                new PPHolonomicDriveController(
                                                new PIDConstants(SwerveConstants.PathPlannerTranslationPIDConstants.kP,
                                                                SwerveConstants.PathPlannerTranslationPIDConstants.kI,
                                                                SwerveConstants.PathPlannerTranslationPIDConstants.kD),
                                                new PIDConstants(SwerveConstants.PathPlannerRotationPIDConstants.kP,
                                                                SwerveConstants.PathPlannerRotationPIDConstants.kI,
                                                                SwerveConstants.PathPlannerRotationPIDConstants.kD)),
                                SwerveConstants.kPPConfig,

                                () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
                                swerve);
    }
    
}
