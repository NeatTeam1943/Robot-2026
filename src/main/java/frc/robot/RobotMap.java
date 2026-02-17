package frc.robot;

import com.ctre.phoenix6.configs.FeedbackConfigs;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.XboxController;
import frc.lib.util.SwerveModuleConstants;

public final class RobotMap {

        public static class NeckTransportMap {
                public static final int kMotorPort = 62;
                public static final int kEntryPhotoSwitchPort = 0;
                public static final int kExitPhotoSwitchPort = 0;
        }

        public static class StorageTransportConstants {
                public static final int kMotorPort = 61;
        }

        public final static class ClimbMap {
                public static final double threshold = 1; // to be added
                public static final int kMotorPort = 5;
        }

        public static final class SwerveMap {
                public static final int kPigeonID = 1;
                public static final int kModuleCount = 4;

                /* Module Specific Constants */
                public static final class FrontLeftModule { // A1
                        public static final int kModuleNumber = 0;
                        public static final int kAngleMotorPort = 11;
                        public static final int kDriveMotorPort = 12;
                        public static final int kCanCoderID = 13;
                        public static final Rotation2d kAngleOffset = Rotation2d.fromDegrees(52.47);
                        public static final SwerveModuleConstants kConstants = new SwerveModuleConstants(
                                        kDriveMotorPort,
                                        kAngleMotorPort,
                                        kCanCoderID, kAngleOffset);
                }

                public static final class FrontRightModule { // B2
                        public static final int kModuleNumber = 1;
                        public static final int kAngleMotorPort = 41;
                        public static final int kDriveMotorPort = 42;
                        public static final int kCanCoderID = 43;
                        public static final Rotation2d kAngleOffset = Rotation2d.fromDegrees(-65.74);
                        public static final SwerveModuleConstants kConstants = new SwerveModuleConstants(
                                        kDriveMotorPort,
                                        kAngleMotorPort,
                                        kCanCoderID, kAngleOffset);
                }

                public static final class BackLeftModule { // B1
                        public static final int kModuleNumber = 2;
                        public static final int kAngleMotorPort = 21;
                        public static final int kDriveMotorPort = 22;
                        public static final int kCanCoderID = 23;
                        public static final Rotation2d kAngleOffset = Rotation2d.fromDegrees(95.63);
                        public static final SwerveModuleConstants kConstants = new SwerveModuleConstants(
                                        kDriveMotorPort,
                                        kAngleMotorPort,
                                        kCanCoderID, kAngleOffset);
                }

                public static final class BackRightModule { // A2
                        public static final int kModuleNumber = 3;
                        public static final int kAngleMotorPort = 31;
                        public static final int kDriveMotorPort = 32;
                        public static final int kCanCoderID = 33;
                        public static final Rotation2d kAngleOffset = Rotation2d.fromDegrees(
                                        66.45);
                        public static final SwerveModuleConstants kConstants = new SwerveModuleConstants(
                                        kDriveMotorPort,
                                        kAngleMotorPort,
                                        kCanCoderID, kAngleOffset);
                }
        }

        public static final class MotorCurrentLimits {

                public static final int kSupplyCurrentLimit = 40;
                public static final boolean kSupplyCurrentLimitEnable = true;
        }

        public static final class ControllerMap {

                public static final double kStickDeadband = 0.1;

                public static final class DriveController {
                        public static final int kDriverControllerPort = 0;
                        public static final int kTranslationAxis = XboxController.Axis.kLeftX.value;
                        public static final int kStrafeAxis = XboxController.Axis.kLeftY.value;
                        public static final int kRotationAxis = XboxController.Axis.kRightX.value;
                }

                public static final class MechanismController {
                        public static final int kMechanisemControllerPort = 1;
                }

        }

        public static final class VisionMap {
                public static String klimelightName = "limelight-neat";
        }

        public static class IntakeMap {
                public static final class intake {
                        public static final int kMotorPort = 0; // TODO: Need to be set
                }

                public static final class intakeAxis {
                        public static final int kAxisPort = 0; // TODO: Need to be set
                        public static final int kMagnetSwitchPort = 0;// TODO: Need to be set
                        public static final double kMotorToGearBoxRatio = 1.0 / 12.0; // this is the gear ratio from the motor to the intake axis
                        public static final double kPullyToSprocketRatio = 24 /44; // this is the gear ratio from the pully to the sprocket
                        public static final double kSprocketToIntakeRatio = 22 / 30; // this is the gear ratio from the sprocket to the intake
                        public static final double kSensorToMechanisemRatio = kMotorToGearBoxRatio * kPullyToSprocketRatio * kSprocketToIntakeRatio; // this is
                                                                                                            // the gear
                                                                                                            // ratio
                                                                                                            // from the
                                                                                                            // IntakeAxisMotor
                                                                                                            // to the
                                                                                                            // actual
                                                                                                            // intake.
                                                                                                            // the
                                                                                                            // ratios go
                                                                                                            // by order
                                                                                                            // from the
                                                                                                            // motor to
                                                                                                            // the
                                                                                                            // mechanisem
                                                                                                            // // TODO :
                                                                                                            // verify
                                                                                                            // this
                                                                                                            // ratio
                        public static final FeedbackConfigs kIntakeAxisMotorFeedbackConfigs = new FeedbackConfigs()
                                        .withSensorToMechanismRatio(kSensorToMechanisemRatio);
                }

        }

        public static class ShooterMap {
                public static final int kMasterMotorPort = 6; // TODO: Needs to be set
                public static final int kFollowerMotorPort = 7; // TODO: Needs to be set
                public static final int kBallDetectorSwitchPort = 0; // TODO: Needs to be set
                public static final int kMotorPort = 53;
                public static final int kAxisPort = 54;
                public static final int kMagnetSwitchPort = 2;

        }
}
