package frc.robot.Constants;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import frc.lib.util.COTSTalonFXSwerveConstants;

public class SwerveConstants {
        public static final class SysidConstants {
                public static final double kVoltsMutableMagnitude = 0;
                public static final double kMetersMutableInitialMagnitude = 0;
                public static final double kMetersPerSecondMutableValue = 0;
                public static final double kVoltsPerSecondOfMagnitude = 0.3;
                public static final double kVoltsOfMagnitude = 4;
                public static final double kSecondOfMagnitude = 10;
        }

        public static final int kXControllerTranslationMultiplier = -1;
        public static final int kYControllerTranslationMultiplier = -1;
        public static final DCMotor kDriveGearbox = DCMotor.getFalcon500(1);

        public static final COTSTalonFXSwerveConstants kChosenModule = COTSTalonFXSwerveConstants.SDS.MK4n
                        .Falcon500(COTSTalonFXSwerveConstants.SDS.MK4n.driveRatios.L2);

        public static final int kPigeonMountingAngle = 90;

        /* Drivetrain Constants */
        public static final double kTrackWidth = Units.inchesToMeters(21.73);
        public static final double kWheelBase = Units.inchesToMeters(21.73);
        public static final double kWheelCircumference = kChosenModule.wheelCircumference;

        /*
         * Swerve Kinematics
         * No need to ever change this unless you are not doing a traditional
         * rectangular/square 4 module swerve
         */
        public static final SwerveDriveKinematics kSwerveKinematics = new SwerveDriveKinematics(
                        new Translation2d(kWheelBase / 2.0, kTrackWidth / 2.0),
                        new Translation2d(kWheelBase / 2.0, -kTrackWidth / 2.0),
                        new Translation2d(-kWheelBase / 2.0, kTrackWidth / 2.0),
                        new Translation2d(-kWheelBase / 2.0, -kTrackWidth / 2.0));

        public static final Translation2d[] kModuleTranslations = new Translation2d[] {
                        new Translation2d(kTrackWidth / 2.0, kWheelBase / 2.0),
                        new Translation2d(kTrackWidth / 2.0, -kWheelBase / 2.0),
                        new Translation2d(-kTrackWidth / 2.0, kWheelBase / 2.0),
                        new Translation2d(-kTrackWidth / 2.0, -kWheelBase / 2.0)
        };

        /* Module Gear Ratios */
        public static final double kDriveGearRatio = kChosenModule.driveGearRatio;
        public static final double kAngleGearRatio = kChosenModule.angleGearRatio;

        /* Motor Inverts */
        public static final InvertedValue kAngleMotorInvert = kChosenModule.angleMotorInvert;
        public static final InvertedValue kDriveMotorInvert = kChosenModule.driveMotorInvert;

        /* Angle Encoder Invert */
        public static final SensorDirectionValue kCancoderInvert = kChosenModule.cancoderInvert;

        /* PathPlanner configuration */
        public static final double kRobotMassKg = 45;
        public static final double kRobotLength = 0.69;
        public static final double kRobotWidth = 0.69;
        public static final double kMOIEstimationConstant = 1 / 12;
        public static final double kRobotMOI = kMOIEstimationConstant * kRobotMassKg
                        * (Math.pow(kRobotLength, 2) + Math.pow(kRobotWidth, 2));
        public static final double kWheelCOF = 1.2;
        public static final double kDriveMotorReduction = 5.96;
        public static final int kDriveMotorCurrentLimit = 24;
        public static final double kWheelRadiusMeters = Units.inchesToMeters(0.787402);

        public static final class PathPlannerTranslationPIDConstants {
                public static final double kP = 0.01;
                public static final double kI = 0.0;
                public static final double kD = 0.0;
        }

        public static final class PathPlannerRotationPIDConstants {
                public static final double kP = 0.01;
                public static final double kI = 0.0;
                public static final double kD = 0.0;
        }

        // PathPlanner configuration
        public static final double kRobotMassKgOld = 45;
        public static final double kRobotMOIOld = 1 / 12.0 * kRobotMassKg * (2 * 0.69 * 0.69);
        public static final double kWheelCOFOld = 1.2;
        public static final double kDriveMotorReductionOld = 5.96;
        public static final int kDriveMotorCurrentLimitOld = 24;
        public static final double kWheelRadiusMetersOld = Units.inchesToMeters(0.787402);

        public static final Translation2d[] kModuleTranslationsOld = new Translation2d[] {
                        new Translation2d(kTrackWidth / 2.0, kWheelBase / 2.0),
                        new Translation2d(kTrackWidth / 2.0, -kWheelBase / 2.0),
                        new Translation2d(-kTrackWidth / 2.0, kWheelBase / 2.0),
                        new Translation2d(-kTrackWidth / 2.0, -kWheelBase / 2.0)
        };

        public static final RobotConfig kPPConfigOld = new RobotConfig(
                        kRobotMassKgOld,
                        kRobotMOIOld,
                        new ModuleConfig(
                                        kWheelRadiusMetersOld,
                                        4.5,
                                        kWheelCOFOld,
                                        kDriveGearbox.withReduction(kDriveMotorReductionOld),
                                        kDriveMotorCurrentLimitOld,
                                        1),
                        kModuleTranslationsOld);

        public static final double kMaxAutoVelocity = 4.5;

        public static final RobotConfig kPPConfig = new RobotConfig(
                        kRobotMassKg,
                        kRobotMOI,
                        new ModuleConfig(
                                        kWheelRadiusMeters,
                                        kMaxAutoVelocity,
                                        kWheelCOF,
                                        kDriveGearbox.withReduction(kDriveMotorReduction),
                                        kDriveMotorCurrentLimit,
                                        1),
                        kModuleTranslations);

        /* Swerve Current Limiting */
        public static final int kAngleCurrentLimit = 25;
        public static final int kAngleCurrentThreshold = 40;
        public static final double kAngleCurrentThresholdTime = 0.1;
        public static final boolean kAngleEnableCurrentLimit = true;

        public static final int kDriveCurrentLimit = 35;
        public static final int kDriveCurrentThreshold = 60;
        public static final double kDriveCurrentThresholdTime = 0.1;
        public static final boolean kDriveEnableCurrentLimit = true;

        /*
         * These values are used by the drive falcon to ramp in open loop and closed
         * loop driving.
         * We found a small open loop ramp (0.25) helps with tread wear, tipping, etc
         */
        public static final double kOpenLoopRamp = 0.25;
        public static final double kClosedLoopRamp = 0.0;

        /* Angle Motor PID Values */
        public static final double kAngleKP = kChosenModule.angleKP;
        public static final double kAngleKI = kChosenModule.angleKI;
        public static final double kAngleKD = kChosenModule.angleKD;

        /* Drive Motor PID Values */
        public static final double kDriveKP = 0.12;
        public static final double kDriveKI = 0.0;
        public static final double kDriveKD = 0.0;
        public static final double kDriveKF = 0.0;

        /* Drive Motor Characterization Values From SYSID */
        public static final double kDriveKS = 0.32;
        public static final double kDriveKV = 1.51;
        public static final double kDriveKA = 0.27;

        // Angle Motor Stator Current Limiting
        public static final boolean kAngleEnableStatorCurrentLimit = true; // Enable[]\ or disable stator current
                                                                           // limiting
        public static final double kAngleStatorCurrentLimit = 40.0; // Stator current limit in Amperes
        public static final double kAngleStatorCurrentThreshold = 45.0; // Threshold current in Amperes to trigger
                                                                        // limiting
        public static final double kAngleStatorCurrentThresholdTime = 0.1; // Time in seconds before limiting is applied

        // Drive Motor Stator Current Limiting
        public static final boolean kDriveEnableStatorCurrentLimit = true; // Enable or disable stator current limiting
        public static final double kDriveStatorCurrentLimit = 24.0; // Stator current limit in Amperes
        public static final double kDriveStatorCurrentThreshold = 55.0; // Threshold current in Amperes to trigger
                                                                        // limiting
        public static final double kDriveStatorCurrentThresholdTime = 0.1; // Time in seconds before limiting is applied

        /* Swerve Profiling Values */
        /** Meters per Second */
        public static double kMaxSpeed = 4.5;

        /** Radians per Second */
        public static final double kMaxAngularVelocity = 6.283;

        /* Neutral Modes */
        public static final NeutralModeValue kAngleNeutralMode = NeutralModeValue.Brake;
        public static final NeutralModeValue kDriveNeutralMode = NeutralModeValue.Coast;

        public static final class AutoConstants {
                public static final double kMaxSpeedMetersPerSecond = 3;
                public static final double kMaxAccelerationMetersPerSecondSquared = 3;
                public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
                public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

                public static final double kPXController = 1;
                public static final double kPYController = 1;
                public static final double kPThetaController = 1;

                /* Constraint for the motion profilied robot angle controller */
                public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
                                kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
        }

        public static final class PoseConstants {
                public static final double kYawRate = 0.0;
                public static final double kPitch = 0.0;
                public static final double kPitchRate = 0.0;
                public static final double kRoll = 0.0;
                public static final double kRollRate = 0.0;

        }

}
