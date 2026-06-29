
package frc.robot.Commands.TurretCommands;

import java.util.function.Supplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.StaticTurretConstants;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Utils.AutoAimCalculator;

/**
 * AutoAimCommand automatically aims the turret at the hub using geometric
 * calculations.
 * 
 * This command uses the AutoAimCalculator to determine the optimal turret angle
 * based on:
 * 1. The robot's current position from the pose estimator
 * 2. The turret's fixed offset position on the robot
 * 3. The hub's middle position on the field
 * 
 * The calculation uses the law of cosines to form a triangle between:
 * - Robot center
 * - Turret position (robot center + offset)
 * - Hub middle
 * 
 * This allows precise aiming regardless of the robot's position on the field.
 */
public class AutoAimCommand {

        /**
         * Creates a command that automatically aims the turret at the hub.
         * 
         * @param turret          The turret subsystem to control
         * @param botPoseSupplier A supplier that provides the current robot position
         *                        (from SwervePoseEstimator)
         * @return A Command that continuously aims the turret at the hub
         */
        public static Command autoAim(Swerve swerve, Supplier<Translation2d> botPoseSupplier,
                        CommandXboxController controller) {
                PIDController rotationController = new PIDController(SwerveConstants.AutoAimConstants.kP,
                                SwerveConstants.AutoAimConstants.kI, SwerveConstants.AutoAimConstants.kD);
                rotationController.setTolerance(SwerveConstants.AutoAimConstants.kToleranceDegrees);
                return Commands.run(() -> {
                        Translation2d botPose = botPoseSupplier.get();
                        SmartDashboard.putBoolean(DashboardConstants.AutoAimConstants.kIsValidTriangleKey, false);

                        // Calculate the target angle to aim at the hub
                        double targetAngle = AutoAimCalculator.calculateAutoAimAngle(botPose);
                        SmartDashboard.putNumber("autoAimTarget", targetAngle);
                        SmartDashboard.putNumber("Calc", rotationController.calculate(
                                        (swerve.getGyroYaw().getDegrees() - targetAngle) % 360
                                                        / 360.0));

                        swerve.drive(
                                        new Translation2d(Math.abs(controller
                                                        .getLeftX()) > ControllerConstants.kDeadbandReset ? controller
                                                                        .getLeftX()
                                                                        * SwerveConstants.AutoAimConstants.kOutPutReductionPrecent
                                                                        : 0,
                                                        Math.abs(controller
                                                                        .getLeftY()) > ControllerConstants.kDeadbandReset
                                                                                        ? controller.getLeftY()
                                                                                                        * SwerveConstants.AutoAimConstants.kOutPutReductionPrecent
                                                                                        : 0),
                                        rotationController.calculate(
                                                        (swerve.getGyroYaw().getDegrees() - targetAngle) % 360
                                                                        / 360.0), /*
                                                                                   * % 360 because of overflow of gyro
                                                                                   * / 360 so value is between -1 and 1
                                                                                   */
                                        false);

                        // Dashboard debugging
                        SmartDashboard.putNumber(DashboardConstants.AutoAimConstants.kTargetAngleKey, targetAngle);
                        SmartDashboard.putNumber(DashboardConstants.AutoAimConstants.kCurrentSwerveAngleKey,
                                        swerve.getGyroYaw().getDegrees());
                        SmartDashboard.putString(DashboardConstants.AutoAimConstants.kSwervePositionKey,
                                        botPose.toString());

                        // Calculate distances for debugging
                        Translation2d hubMiddle = frc.robot.Constants.FieldConstants.getHubMiddle();
                        Translation2d turretPosition = botPose
                                        .plus(StaticTurretConstants.AutoAimConstants.kTurretOffset);
                        double distanceRobotToHub = botPose.getDistance(hubMiddle);
                        double distanceTurretToHub = turretPosition.getDistance(hubMiddle);

                        SmartDashboard.putNumber(DashboardConstants.AutoAimConstants.kDistanceRobotToHubKey,
                                        distanceRobotToHub);
                });
        }
}
