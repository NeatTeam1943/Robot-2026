package frc.robot.Constants;

import frc.robot.RobotMap;

public class DashboardConstants {

    public static final String kAutoChooserKey = "Auto";

    public static final class SwerveKeyConstants {
        public static final String kCurrentPoseKey = "CurrentPose";
        public static final String kFieldPoseEstimateKey = "Field Pose est";
        public static final String kGyroAngleKey = "Gyro Angle";
        public static final String kModKey = "Mod: ";
        public static final String kCANcoderKey = " CANcoder";
        public static final String kAngleKey = " Angle";
        public static final String kVelocityKey = " Velocity";
        public static final String kDistanceFromHub = "Distance From hub";
        public static final String kMt2Key = "Mt2 - ";
        public static final String kPoseEstimatorKey = "Pose Estimator - ";
    }

    public static final class ClimberConstans {
        public static final String kClimberPositionKey = "Climber Position";
    }

    public static final class ShooterConstants {
        public static final String kSetShooterRpsKey = "SetRps";
        public static final String kShooterRpsKey = "Shooter's RPS";
        public static final String kShootersRpmKey = "Shooter's RPM";
        public static final String kWantedRpsKey = "Wanted RPS";
    }

    public static final class TurretConstants {
        public static final String kMotorSpeedValueKey = "CurrentMotorSpeed";
        public static final String kEncoderValueKey = "EncoderValue";
        public static final String kSetTurretAngleKey = "SetTurretAngle";
    }

    public static final class VisionConstants {
        public static final String kVisionKey = "Vision/";
        public static final String kPoseKey = "/Pose";
        public static final String kAmbiguityKey = "/Ambiguity";
        public static final String kTagCountKey = "/TagCount";

    }

    public static final class IntakeConstants {
        public static final String kintakeencoder = "intakeencoder";
        public static final String kMagnetPort = "Port " + RobotMap.IntakeMap.intakeAxis.kMagnetSwitchPort
                + "/IntakeAxis";

    }

    public static final class BackupKeybindConstants {
        public static final String kIntakeAxisBackup = "Intake Axis Backup";
        public static final String kShooterBackup = "Shooter Backup";
    }

    public static final class NeckConstants {
        public static final String kPhotoSwitchPort = "Port " + RobotMap.NeckTransportMap.kEntryPhotoSwitchPort
                + " /axisMagnet";
    }

    public static final class AutoAimConstants {
        public static final String kAutoAimKey = "AutoAim/";
        public static final String kTargetAngleKey = kAutoAimKey + "TargetAngle";
        public static final String kCurrentSwerveAngleKey = kAutoAimKey + "CurrentSwerveAngle";
        public static final String kIsValidTriangleKey = kAutoAimKey + "IsVAalidAutoAimPosition";
        public static final String kDistanceRobotToHubKey = kAutoAimKey + "DistanceRobotToHub";
        public static final String kDistanceSwerveToHubKey = kAutoAimKey + "DistanceSwerveToHub";
        public static final String kSwervePositionKey = kAutoAimKey + "SwervePosition";
    }

    /** Shared NetworkTables keys for desktop simulation and 3D telemetry. */
    public static final class SimulationKeyConstants {
        public static final String kComponentPosesKey = "Robot/ComponentPoses";
        public static final String kPoseKey = "Robot/Pose";
        public static final String kSwerveDesiredStatesKey = "Robot/Swerve/DesiredStates";
        public static final String kSwerveMeasuredStatesKey = "Robot/Swerve/MeasuredStates";
        public static final String kZeroComponentPosesKey = "Robot/ZeroComponentPoses";
        public static final String kZeroPoseKey = "Robot/ZeroPose";
        public static final String kActualPoseKey = "Simulation/ActualPose";
        public static final String kBatteryVoltsKey = "Simulation/BatteryVolts";
        public static final String kDriveTestEnabledKey = "Simulation/DriveTestEnabled";
        public static final String kDriverControllerConnectedKey = "Simulation/DriverControllerConnected";
        public static final String kDriverLeftXKey = "Simulation/DriverLeftX";
        public static final String kDriverLeftYKey = "Simulation/DriverLeftY";
        public static final String kDriverRightXKey = "Simulation/DriverRightX";
        public static final String kMechControllerConnectedKey = "Simulation/MechControllerConnected";
        public static final String kMechLeftXKey = "Simulation/MechLeftX";
        public static final String kMechLeftYKey = "Simulation/MechLeftY";
        public static final String kFuelHeldKey = "Simulation/FuelHeld";
        public static final String kFuelInStorageKey = "Simulation/FuelInStorage";
        public static final String kFuelInNeckKey = "Simulation/FuelInNeck";
        public static final String kShotStatusKey = "Simulation/ShotStatus";
        public static final String kIntakeStatusKey = "Simulation/IntakeStatus";
        public static final String kFuelScoredKey = "Simulation/FuelScored";
        public static final String kFuelPosesKey = "Simulation/FuelPoses";
        public static final String kFuelHeldPosesKey = "Simulation/FuelHeldPoses";
        public static final String kModuleKey = "Simulation/Module";
        public static final String kNeckHasBallKey = "Simulation/NeckHasBall";
        public static final String kOdometryErrorMetersKey = "Simulation/OdometryErrorMeters";
        public static final String kRobotEnabledKey = "Simulation/RobotEnabled";
        public static final String kShooterLoadedKey = "Simulation/ShooterLoaded";
        public static final String kSpeedMetersPerSecondKey = "Simulation/SpeedMetersPerSecond";
        public static final String kSwerveCurrentCommandKey = "Simulation/SwerveCurrentCommand";
        public static final String kTeleopEnabledKey = "Simulation/TeleopEnabled";
        public static final String kTestOmegaRadiansPerSecondKey = "Simulation/TestOmegaRadiansPerSecond";
        public static final String kTestVxMetersPerSecondKey = "Simulation/TestVxMetersPerSecond";
        public static final String kTestVyMetersPerSecondKey = "Simulation/TestVyMetersPerSecond";
        public static final String kTotalCurrentAmpsKey = "Simulation/TotalCurrentAmps";
        public static final String kZeroComponentsKey = "Simulation/ZeroComponents";
    }
}
