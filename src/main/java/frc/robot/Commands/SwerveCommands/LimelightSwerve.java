package frc.robot.Commands.SwerveCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotMap;
import frc.robot.Constants.VisionConstants;
import frc.robot.Utils.LimelightHelpers;
import frc.robot.Subsystems.Swerve.Swerve;

/**
 * this should contain eveything related to limelight input based swerve
 * commands
 */
public class LimelightSwerve {

    public static Command AlignInFrontOfTag(Swerve swerve) {
        PIDController xController = new PIDController(VisionConstants.kDriveP, VisionConstants.kDriveI,
                VisionConstants.kDriveD);
        PIDController yController = new PIDController(VisionConstants.kDriveP, VisionConstants.kDriveI,
                VisionConstants.kDriveD);
        PIDController rotationController = new PIDController(VisionConstants.kRotationP, VisionConstants.kRotationI,
                VisionConstants.kRotationD);

        return Commands.startRun(() -> {
            xController.reset(); // reset the controller from last use ( delets error logs)
            xController.setSetpoint(VisionConstants.kWantedDistanceFromTag);
            yController.reset(); // reset the controller from last use ( delets error logs)
            yController.setSetpoint(VisionConstants.kWantedDistanceFromTag);
            rotationController.reset(); // reset the controller from last use ( delets error logs)
            rotationController.setSetpoint(VisionConstants.kWantedRelativeToTagAngle); // meters change this based on
                                                                                       // what u want
        }, () -> {
            swerve.drive(
                    axisValues(xController, yController),
                    rotaionValue(rotationController), false);
        }, swerve);

    }

private static double rotaionValue(PIDController rotationController) {
        return rotationController.calculate(LimelightHelpers.getBotPose_TargetSpace(RobotMap.VisionMap.klimelightName)[5]);
}

    private static Translation2d axisValues(PIDController xController, PIDController yController) {
        return new Translation2d(
                xValue(xController),
                yValue(yController));
    }

private static double yValue(PIDController yController) {
        return yController.calculate(
                LimelightHelpers.getBotPose_TargetSpace(RobotMap.VisionMap.klimelightName)[1]);
}

    private static double xValue(PIDController xController) {
        return xController.calculate(
                LimelightHelpers.getBotPose_TargetSpace(RobotMap.VisionMap.klimelightName)[0]);
    }

}
