package frc.robot.Subsystems.Swerve;

import frc.robot.Constants.RobotMode;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj.RobotBase;

import frc.robot.RobotMap;
// import frc.robot.Utils.SwerveUtils;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.Utils.SwerveUtils;
import frc.lib.sim.VisionSimulation;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;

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

        private final SwerveSimulation mSimulation; // null unless running the desktop simulator
        private final VisionSimulation mVisionSimulation; // null unless running the desktop simulator
        private final GyroIO mGyroIO;
        private final GyroIOInputsAutoLogged mGyroInputs = new GyroIOInputsAutoLogged();
        private SwerveDrivePoseEstimator swervePoseEstimator;
        private final Field2d field2d = new Field2d();
        protected SwerveModule[] mSwerveMods;
        private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
                        SwerveConstants.kModuleTranslations);
        private SpeedByTagSupplier mSpeedByTagSupplier;
        // Since we are using a holonomic drivetrain, the rotation component of this
        // pose
        // represents the goal holonomic rotation

        /**
         * @param gyroIO     the gyro
         * @param moduleIOs  the four modules, indexed by module number
         * @param simulation the drivetrain simulation world, or null on a real robot
         */
        public Swerve(GyroIO gyroIO, ModuleIO[] moduleIOs, SwerveSimulation simulation) {
                mGyroIO = gyroIO;
                mSimulation = simulation;
                mGyroIO.updateInputs(mGyroInputs);

                mSwerveMods = new SwerveModule[moduleIOs.length];
                for (int i = 0; i < moduleIOs.length; i++) {
                        mSwerveMods[i] = new SwerveModule(i, moduleIOs[i]);
                }

                swervePoseEstimator = new SwerveDrivePoseEstimator(SwerveConstants.kSwerveKinematics, getGyroYaw(),
                                getModulePositions(), new Pose2d());
                mSpeedByTagSupplier = new SpeedByTagSupplier(() -> getPose());
                // Stands in for the Limelights, which do not exist in the simulator.
                mVisionSimulation = simulation == null ? null
                                : new VisionSimulation(VisionConstants.kSimCameras, VisionConstants.kSimConfig,
                                                () -> simulation.getChassisPhysics().getPose(),
                                                () -> simulation.getDisplayPose(simulation.getChassisPhysics().getPose()),
                                                swervePoseEstimator);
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

                Logger.recordOutput(SimulationKeyConstants.kSwerveDesiredStatesKey, desiredStates);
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
                // Convert the gyro's yaw angle to a Rotation2d
                return Rotation2d.fromDegrees(mGyroInputs.yawDegrees);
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
                mGyroIO.updateInputs(mGyroInputs);
                Logger.processInputs("Swerve/Gyro", mGyroInputs);
                for (SwerveModule mod : mSwerveMods) {
                        mod.updateInputs();
                }
                double distance = FieldMath.distanceToHub(mSpeedByTagSupplier.getRobotPose());

                SmartDashboard.putNumber(DashboardConstants.SwerveKeyConstants.kDistanceFromHub, distance);
                if (RobotBase.isReal()) {
                        SwerveUtils.megaTagPoseEstimator(swervePoseEstimator, mGyroInputs.yawDegrees);
                } else if (mVisionSimulation != null) {
                        mVisionSimulation.update();
                }
                swervePoseEstimator.update(getGyroYaw(), getModulePositions());
                field2d.setRobotPose(getPose());
                Logger.recordOutput(SimulationKeyConstants.kZeroPoseKey, new Pose2d());
                // In simulation the pose is lifted and tilted while on a bump.
                Logger.recordOutput(SimulationKeyConstants.kPoseKey, getDisplayPose3d());
                Logger.recordOutput(SimulationKeyConstants.kSwerveMeasuredStatesKey, getModuleStates());
                displayDashboard();
        }

        /* ---------------------------- Simulation ---------------------------- */

        @Override
        public void simulationPeriodic() {
                if (mSimulation != null) {
                        mSimulation.update();
                        // Shows which command is driving the robot (handy when it won't move).
                        Command currentCommand = getCurrentCommand();
                        Logger.recordOutput(SimulationKeyConstants.kSwerveCurrentCommandKey,
                                currentCommand != null ? currentCommand.getName() : "None");
                }
        }

        /** The simulated chassis (null on a real robot). */
        /** The robot pose as the 3D view draws it (lifted and tilted on a bump in simulation). */
        public Pose3d getDisplayPose3d() {
                return mSimulation != null ? mSimulation.getDisplayPose(getPose()) : new Pose3d(getPose());
        }

        public SwervePhysics getSimulationChassis() {
                return mSimulation != null ? mSimulation.getChassisPhysics() : null;
        }

        /** Battery current drawn by the drivetrain, in amps. */
        public double getSupplyCurrentAmps() {
                if (mSimulation != null) {
                        return mSimulation.getSupplyCurrentAmps();
                }
                double totalCurrent = 0;
                for (SwerveModule mod : mSwerveMods) {
                        totalCurrent += mod.getDriveSupplyCurrentAmps();
                }
                return totalCurrent;
        }

        public static Swerve create() {
            if (RobotMode.isReplay()) {
                ModuleIO[] emptyModules = { new ModuleIO() {
                }, new ModuleIO() {
                }, new ModuleIO() {
                }, new ModuleIO() {
                } };
                return new Swerve(new GyroIO() {
                }, emptyModules, null);
            }

            GyroIOPigeon2 gyroIO = new GyroIOPigeon2();
            ModuleIOTalonFX[] moduleIOs = {
                    new ModuleIOTalonFX(RobotMap.SwerveMap.FrontLeftModule.kConstants),
                    new ModuleIOTalonFX(RobotMap.SwerveMap.FrontRightModule.kConstants),
                    new ModuleIOTalonFX(RobotMap.SwerveMap.BackLeftModule.kConstants),
                    new ModuleIOTalonFX(RobotMap.SwerveMap.BackRightModule.kConstants)
            };
            if (RobotMode.isReal()) {
                return new Swerve(gyroIO, moduleIOs, null);
            }

            // The simulation compares its true pose with the robot's own estimate, which only exists
            // once the Swerve subsystem has been built.
            Swerve[] swerve = new Swerve[1];
            SwerveSimulation simulation = new SwerveSimulation(moduleIOs, gyroIO,
                    () -> swerve[0] != null ? swerve[0].getPose() : new Pose2d());
            swerve[0] = new Swerve(gyroIO, moduleIOs, simulation);
            return swerve[0];
        }
}
