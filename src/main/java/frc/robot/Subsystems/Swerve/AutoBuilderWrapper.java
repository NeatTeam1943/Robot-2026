package frc.robot.Subsystems.Swerve;

import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants.SimulationConstants;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.SwerveConstants;

public class AutoBuilderWrapper {
    public static void ConfigureAutoBuilder(Swerve swerve) {
        try {
            AutoBuilder.configure(
                    swerve::getPose, // Robot pose supplier
                    swerve::setPose, // Method to reset odometry (will be called if your auto has a starting pose)
                    swerve::getRobotRelativeSpeeds, // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
                    swerve::runPureVelocity, // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds
                    new PPHolonomicDriveController( // PPHolonomicController is the built in path following controller
                                                    // for holonomic drive trains
                            new PIDConstants(SwerveConstants.PathPlannerTranslationPIDConstants.kP, // Translation PID
                                                                                                    // configuration
                                    SwerveConstants.PathPlannerTranslationPIDConstants.kI,
                                    SwerveConstants.PathPlannerTranslationPIDConstants.kD),
                            new PIDConstants(SwerveConstants.PathPlannerRotationPIDConstants.kP, // Rotation PID
                                                                                                 // configuration
                                    SwerveConstants.PathPlannerRotationPIDConstants.kI,
                                    SwerveConstants.PathPlannerRotationPIDConstants.kD)),
                    RobotBase.isSimulation()
                            ? SimulationConstants.getPathPlannerConfig()
                            : SwerveConstants.kPPConfig, // Correct physical parameters for desktop only
                    () -> {
                        // Boolean supplier that controls when the path will be mirrored for the red
                        // alliance
                        var alliance = DriverStation.getAlliance();
                        if (alliance.isPresent()) {
                            return alliance.get() == DriverStation.Alliance.Red;
                        }
                        return false;
                    },
                    swerve // Reference to this subsystem to set requirements
            );
        } catch (Exception e) {
            System.err.println("Failed to configure AutoBuilder: " + e.getMessage());
            e.printStackTrace();
        }
    }

    public static SendableChooser<Command> getAutoChooser() {
         return AutoBuilder.buildAutoChooser();
    }
}
