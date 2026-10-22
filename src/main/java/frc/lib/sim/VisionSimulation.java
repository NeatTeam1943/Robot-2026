package frc.lib.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Timer;

/**
 * Simulated Limelights. On the real robot every Limelight reports a MegaTag2 pose of the robot, which
 * {@code SwerveUtils.megaTagPoseEstimator} adds to the pose estimator. In the simulator there is no Limelight, so
 * this works out which AprilTags each camera would see from the robot's true pose and adds a pose measurement
 * (the true pose with some noise that grows with distance) the same way.
 *
 * <p>
 * A tag is seen when it is in front of the camera, inside the camera's field of view, close enough
 * ({@link Config#maxTagDistanceMeters()}) and facing the camera. Walls and field elements do not block the view.
 * Per camera it logs {@code Vision/<name>/CameraPose}, {@code VisibleTags}, {@code TagCount} and {@code Estimate}.
 *
 * <p>
 * Robot-independent: describe the cameras and the noise below and pass the pose estimator in.
 */
public final class VisionSimulation {

    /** A camera on the robot: mounting pose (robot frame, meters/radians) and field of view. */
    public record Camera(String name, Transform3d robotToCamera, double horizontalFovDegrees,
            double verticalFovDegrees) {
    }

    /**
     * How a camera's view is turned into a pose measurement.
     *
     * @param minTagsForPose                   tags needed before a measurement is added
     * @param latencySeconds                   age of every measurement
     * @param translationNoiseMetersPerMeter   position noise (sigma) per meter of average tag distance
     * @param rotationNoiseRadians             heading noise (sigma); 0 when the real pipeline trusts the gyro
     * @param maxTagDistanceMeters             tags farther than this are not seen
     * @param visionStdDevs                    the trust given to each measurement (x, y, theta)
     */
    public record Config(int minTagsForPose, double latencySeconds, double translationNoiseMetersPerMeter,
            double rotationNoiseRadians, double maxTagDistanceMeters, Matrix<N3, N1> visionStdDevs) {
    }

    /** A tag turned more than this far away from the camera is too edge-on to read. */
    private static final double kMinTagFacing = 0.17; // cosine of about 80 degrees

    private final AprilTagFieldLayout mField;
    private final Random mRandom = new Random();
    private final List<Camera> mCameras;
    private final Config mConfig;
    private final Supplier<Pose2d> mTruePoseSupplier; // where the robot really is
    private final Supplier<Pose3d> mTrueDisplayPoseSupplier; // the same, lifted and tilted on a bump
    private final SwerveDrivePoseEstimator mPoseEstimator;

    /** Uses the WPILib default field, which is the current season's. */
    public VisionSimulation(List<Camera> cameras, Config config, Supplier<Pose2d> truePoseSupplier,
            Supplier<Pose3d> trueDisplayPoseSupplier, SwerveDrivePoseEstimator poseEstimator) {
        this(cameras, config, AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField), truePoseSupplier,
                trueDisplayPoseSupplier, poseEstimator);
    }

    public VisionSimulation(List<Camera> cameras, Config config, AprilTagFieldLayout field,
            Supplier<Pose2d> truePoseSupplier, Supplier<Pose3d> trueDisplayPoseSupplier,
            SwerveDrivePoseEstimator poseEstimator) {
        mCameras = cameras;
        mConfig = config;
        mField = field;
        mTruePoseSupplier = truePoseSupplier;
        mTrueDisplayPoseSupplier = trueDisplayPoseSupplier;
        mPoseEstimator = poseEstimator;
    }

    /** For the Swerve subsystem's periodic method. */
    public void update() {
        Pose2d truePose = mTruePoseSupplier.get();
        Pose3d robotPose = mTrueDisplayPoseSupplier.get();
        List<Translation3d> allLines = new ArrayList<>();
        for (Camera camera : mCameras) {
            Pose3d cameraPose = robotPose.transformBy(camera.robotToCamera());
            List<Pose3d> visibleTags = getVisibleTags(camera, cameraPose);
            String key = "Vision/" + camera.name() + "/";
            Logger.recordOutput(key + "CameraPose", cameraPose);
            Logger.recordOutput(key + "VisibleTags", visibleTags.toArray(new Pose3d[0]));
            Logger.recordOutput(key + "TagCount", visibleTags.size());
            // The vision lines: add this as a "Trajectory" in AdvantageScope's 3D view to see a line from the
            // camera to every tag it sees (camera, tag, camera, tag, ...).
            List<Translation3d> lines = new ArrayList<>();
            for (Pose3d tag : visibleTags) {
                lines.add(cameraPose.getTranslation());
                lines.add(tag.getTranslation());
            }
            Logger.recordOutput(key + "Lines", lines.toArray(new Translation3d[0]));
            allLines.addAll(lines);

            if (visibleTags.size() < mConfig.minTagsForPose()) {
                continue;
            }
            double averageDistance = 0;
            for (Pose3d tag : visibleTags) {
                averageDistance += tag.getTranslation().getDistance(cameraPose.getTranslation());
            }
            averageDistance /= visibleTags.size();

            Pose2d estimate = withNoise(truePose, averageDistance);
            Logger.recordOutput(key + "Estimate", estimate);
            // Use the same trust as the real pipeline's measurements.
            mPoseEstimator.setVisionMeasurementStdDevs(mConfig.visionStdDevs());
            mPoseEstimator.addVisionMeasurement(estimate, Timer.getFPGATimestamp() - mConfig.latencySeconds());
        }
        Logger.recordOutput("Vision/Lines", allLines.toArray(new Translation3d[0]));
    }

    private List<Pose3d> getVisibleTags(Camera camera, Pose3d cameraPose) {
        double halfHorizontalFov = Math.toRadians(camera.horizontalFovDegrees()) / 2;
        double halfVerticalFov = Math.toRadians(camera.verticalFovDegrees()) / 2;
        List<Pose3d> visible = new ArrayList<>();
        for (AprilTag tag : mField.getTags()) {
            Pose3d tagPose = tag.pose;
            Translation3d inCamera = tagPose.getTranslation().minus(cameraPose.getTranslation())
                    .rotateBy(cameraPose.getRotation().unaryMinus());
            double distance = inCamera.getNorm();
            if (inCamera.getX() <= 0.05 || distance > mConfig.maxTagDistanceMeters()) {
                continue;
            }
            if (Math.abs(Math.atan2(inCamera.getY(), inCamera.getX())) > halfHorizontalFov
                    || Math.abs(Math.atan2(inCamera.getZ(), inCamera.getX())) > halfVerticalFov) {
                continue;
            }
            // The tag's x axis points out of its face; the camera has to be on that side of it.
            Translation3d tagNormal = new Translation3d(1, 0, 0).rotateBy(tagPose.getRotation());
            Translation3d towardCamera = cameraPose.getTranslation().minus(tagPose.getTranslation());
            if (tagNormal.toVector().dot(towardCamera.toVector()) / distance < kMinTagFacing) {
                continue;
            }
            visible.add(tagPose);
        }
        return visible;
    }

    /** The true pose, off by a random amount that grows with how far away the tags are. */
    private Pose2d withNoise(Pose2d truePose, double averageDistanceMeters) {
        double sigma = mConfig.translationNoiseMetersPerMeter() * averageDistanceMeters;
        Translation2d translation = truePose.getTranslation()
                .plus(new Translation2d(mRandom.nextGaussian() * sigma, mRandom.nextGaussian() * sigma));
        Rotation2d rotation = truePose.getRotation()
                .plus(Rotation2d.fromRadians(mRandom.nextGaussian() * mConfig.rotationNoiseRadians()));
        return new Pose2d(translation, rotation);
    }
}
