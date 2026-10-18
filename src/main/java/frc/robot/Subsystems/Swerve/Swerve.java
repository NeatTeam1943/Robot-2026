package frc.robot.Subsystems.Swerve;

import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;

import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotBase;

import frc.robot.RobotMap;
// import frc.robot.Utils.SwerveUtils;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Utils.SwerveUtils;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;

import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;

public class Swerve extends SubsystemBase {

        private SwerveSimulation mSimulation;
        private final StructPublisher<Pose2d> mZeroPosePublisher =
                NetworkTableInstance.getDefault()
                        .getStructTopic(SimulationKeyConstants.kZeroPoseKey, Pose2d.struct).publish();
        private final StructPublisher<Pose3d> mPosePublisher =
                NetworkTableInstance.getDefault()
                        .getStructTopic(SimulationKeyConstants.kPoseKey, Pose3d.struct).publish();
        private final StructArrayPublisher<SwerveModuleState> mMeasuredStatesPublisher =
                NetworkTableInstance.getDefault()
                        .getStructArrayTopic(SimulationKeyConstants.kSwerveMeasuredStatesKey, SwerveModuleState.struct).publish();
        private final StructArrayPublisher<SwerveModuleState> mDesiredStatesPublisher =
                NetworkTableInstance.getDefault()
                        .getStructArrayTopic(SimulationKeyConstants.kSwerveDesiredStatesKey, SwerveModuleState.struct).publish();
        private SwerveDrivePoseEstimator swervePoseEstimator;
        private final Field2d field2d = new Field2d();
        protected SwerveModule[] mSwerveMods;
        private Pigeon2 gyro;
        private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
                        SwerveConstants.kModuleTranslations);
        private SpeedByTagSupplier mSpeedByTagSupplier;
        // Since we are using a holonomic drivetrain, the rotation component of this
        // pose
        // represents the goal holonomic rotation

        public Swerve() {

                gyro = initGyro();

                mSwerveMods = new SwerveModule[] {
                                new SwerveModule(RobotMap.SwerveMap.FrontLeftModule.kModuleNumber,
                                                RobotMap.SwerveMap.FrontLeftModule.kConstants),
                                new SwerveModule(RobotMap.SwerveMap.FrontRightModule.kModuleNumber,
                                                RobotMap.SwerveMap.FrontRightModule.kConstants),
                                new SwerveModule(RobotMap.SwerveMap.BackLeftModule.kModuleNumber,
                                                RobotMap.SwerveMap.BackLeftModule.kConstants),
                                new SwerveModule(RobotMap.SwerveMap.BackRightModule.kModuleNumber,
                                                RobotMap.SwerveMap.BackRightModule.kConstants)
                };

                swervePoseEstimator = new SwerveDrivePoseEstimator(SwerveConstants.kSwerveKinematics, getGyroYaw(),
                                getModulePositions(), new Pose2d());
                mSpeedByTagSupplier = new SpeedByTagSupplier(() -> getPose());
                if (RobotBase.isSimulation()) {
                        initializeSimulation();
                }

        }

        public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
                SwerveModuleState[] swerveModuleStates = SwerveConstants.kSwerveKinematics
                                .toSwerveModuleStates(
                                                fieldRelative ? ChassisSpeeds.fromFieldRelativeSpeeds(
                                                                translation.getX()
                                                                                * SwerveConstants.kXControllerTranslationMultiplier,
                                                                translation.getY()
                                                                                * SwerveConstants.kYControllerTranslationMultiplier,
                                                                rotation,
                                                                getHeading())
                                                                : new ChassisSpeeds(
                                                                                translation.getX()
                                                                                                * SwerveConstants.kXControllerTranslationMultiplier, // these
                                                                                                                                                     // values
                                                                                // have
                                                                                // a multiplier
                                                                                // since our field
                                                                                // relative and
                                                                                // robot relative
                                                                                // are oposite to
                                                                                // each other since
                                                                                // the robot starts
                                                                                // facing the
                                                                                // driver
                                                                                translation.getY()
                                                                                                * SwerveConstants.kYControllerTranslationMultiplier,
                                                                                rotation));

                setModuleStates(swerveModuleStates);
        }

        public void stopSwerve() {
                drive(new Translation2d(), 0, false);
        }

        public static Command pathFindingCommand(Pose2d targetPose, PathConstraints constraints) {
                return AutoBuilder.pathfindToPose(targetPose, constraints, 0.0);
        }

        /* Used by SwerveControllerCommand in Auto */
        public void setModuleStates(SwerveModuleState[] desiredStates) {

                SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, SwerveConstants.kMaxSpeed);

                mDesiredStatesPublisher.set(desiredStates);
                for (SwerveModule mod : mSwerveMods) {
                        mod.setModuleState(desiredStates[mod.mModuleNumber]);
                }
        }

        // private void megaTagPoseEstimation() {
        // PoseEstimate mt1 = LimelightHelpers
        // .getBotPoseEstimate_wpiBlue(RobotMap.VisionMap.klimelightName);

        // if (SwerveUtils.isValidPoseUpdate(mt1)) {
        // swervePoseEstimator.setVisionMeasurementStdDevs(VecBuilder.fill(.5, .5,
        // 9999999));
        // swervePoseEstimator.addVisionMeasurement(
        // mt1.pose,
        // mt1.timestampSeconds);
        // }
        // }

        public SwerveModuleState[] getModuleStates() {
                SwerveModuleState[] states = new SwerveModuleState[RobotMap.SwerveMap.kModuleCount];
                for (SwerveModule mod : mSwerveMods) {
                        states[mod.mModuleNumber] = mod.getState();
                }
                return states;
        }

        public SwerveModulePosition[] getModulePositions() {
                SwerveModulePosition[] positions = new SwerveModulePosition[4];
                for (SwerveModule mod : mSwerveMods) {
                        positions[mod.mModuleNumber] = mod.getPosition();
                }
                return positions;
        }

        public Pose2d getPose() {
                return swervePoseEstimator.getEstimatedPosition();
        }

        public Translation2d getTranslation() {
                return getPose().getTranslation();
        }

        public void setPose(Pose2d pose) {
                if (mSimulation != null) {
                        mSimulation.resetPose(pose);
                }
                swervePoseEstimator.resetPosition(getGyroYaw(), getModulePositions(), pose);
        }

        public Rotation2d getHeading() {
                return getPose().getRotation();
        }

        public ChassisSpeeds getRobotRelativeSpeeds() {
                return kinematics.toChassisSpeeds(getModuleStates());
        }

        private Pigeon2 initGyro() {
                gyro = new Pigeon2(RobotMap.SwerveMap.kPigeonID);
                gyro.reset();
                Pigeon2Configuration config = new Pigeon2Configuration();
                config.MountPose.MountPoseYaw = SwerveConstants.kPigeonMountingAngle; // Adjust if your Pigeon is
                                                                                      // mounted at an angle
                gyro.getConfigurator().apply(config);
                gyro.setYaw(0);
                return gyro;
        }

        public void runPureVelocity(ChassisSpeeds speeds) {
                var moduleStates = kinematics.toSwerveModuleStates(speeds);
                setModuleStates(moduleStates);
        }

        public void setHeading(Rotation2d heading) {
                swervePoseEstimator.resetPosition(getGyroYaw(), getModulePositions(),
                                new Pose2d(getPose().getTranslation(), heading));
        }

        public void zeroHeading() {
                swervePoseEstimator.resetPosition(getGyroYaw(), getModulePositions(),
                                new Pose2d(getPose().getTranslation(), new Rotation2d()));
        }

        public Rotation2d getGyroYaw() {
                // Convert the Pigeon's yaw angle to a Rotation2d
                return Rotation2d.fromDegrees(gyro.getYaw().getValueAsDouble());
        }

        public void resetModulesToAbsolute() {
                for (SwerveModule mod : mSwerveMods) {
                        mod.resetToAbsolute();
                }
        }

        private void displayDashboard() {
                SmartDashboard.putString(DashboardConstants.SwerveKeyConstants.kCurrentPoseKey,
                                swervePoseEstimator.getEstimatedPosition().toString());

                SmartDashboard.putData(DashboardConstants.SwerveKeyConstants.kFieldPoseEstimateKey, field2d);

                SmartDashboard.putNumber(DashboardConstants.SwerveKeyConstants.kGyroAngleKey,
                                getGyroYaw().getDegrees());

                for (SwerveModule mod : mSwerveMods) {
                        SmartDashboard.putNumber(
                                        DashboardConstants.SwerveKeyConstants.kModKey + mod.mModuleNumber
                                                        + DashboardConstants.SwerveKeyConstants.kCANcoderKey,
                                        mod.getCANcoder().getDegrees());
                        SmartDashboard.putNumber(
                                        DashboardConstants.SwerveKeyConstants.kModKey + mod.mModuleNumber
                                                        + DashboardConstants.SwerveKeyConstants.kAngleKey,
                                        mod.getPosition().angle.getDegrees());
                        SmartDashboard.putNumber(
                                        DashboardConstants.SwerveKeyConstants.kModKey + mod.mModuleNumber
                                                        + DashboardConstants.SwerveKeyConstants.kVelocityKey,
                                        mod.getState().speedMetersPerSecond);
                }
        }

        @Override
        public void periodic() {
                double distance = FieldMath.distanceToHub(mSpeedByTagSupplier.getRobotPose());

                SmartDashboard.putNumber(DashboardConstants.SwerveKeyConstants.kDistanceFromHub, distance);
                if (RobotBase.isReal()) {
                        SwerveUtils.megaTagPoseEstimator(swervePoseEstimator, gyro);
                }
                swervePoseEstimator.update(getGyroYaw(), getModulePositions());
                field2d.setRobotPose(getPose());
                mZeroPosePublisher.set(new Pose2d());
                // In simulation the pose is lifted and tilted while on a bump.
                mPosePublisher.set(mSimulation != null ? mSimulation.getDisplayPose(getPose()) : new Pose3d(getPose()));
                mMeasuredStatesPublisher.set(getModuleStates());
                displayDashboard();
        }

        /* ---------------------------- Simulation ---------------------------- */

        /** Creates the drivetrain simulation; the pose supplier lets it compare against our estimate. */
        private void initializeSimulation() {
                mSimulation = new SwerveSimulation(mSwerveMods, gyro, this::getPose);
        }

        @Override
        public void simulationPeriodic() {
                if (mSimulation != null) {
                        mSimulation.update();
                        // Shows which command is driving the robot (handy when it won't move).
                        Command currentCommand = getCurrentCommand();
                        SmartDashboard.putString(SimulationKeyConstants.kSwerveCurrentCommandKey,
                                currentCommand != null ? currentCommand.getName() : "None");
                }
        }

        /** The simulated chassis (null on a real robot). */
        public SwervePhysics getSimulationChassis() {
                return mSimulation != null ? mSimulation.getChassisPhysics() : null;
        }

        /** Battery current drawn by the simulated drivetrain, in amps. */
        public double getSimulationCurrentDraw() {
                return mSimulation != null ? mSimulation.getSupplyCurrentAmps() : 0;
        }
}
