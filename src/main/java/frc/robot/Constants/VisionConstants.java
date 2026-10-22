package frc.robot.Constants;

import java.util.Arrays;
import java.util.List;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.lib.sim.VisionSimulation;

public final class VisionConstants {
        public static final String[] kCameraNames = {
                        "limelight-front",
                        "limelight-right",
                        "limelight-back"
        };

        public static final double[] kAmbiguityThresholds = {
                        0.7,
                        0.8,
                        0.75
        };

        /**
         * A Limelight on the robot. The mounting pose is where the camera sits in the robot frame (x forward,
         * y left, z up, meters; rotation in degrees).
         */
        public record CameraConfig(String name, String model, int resolutionWidth, int resolutionHeight,
                        double horizontalFovDegrees, double verticalFovDegrees, Transform3d robotToCamera) {
        }

        // TODO: the mounting poses are placeholders; measure them on the robot (they also go in AdvantageScope's
        // config.json "cameras" so the 3D view draws the same cameras).
        public static final CameraConfig kFrontCamera = new CameraConfig("limelight-front", "Limelight 4", 1280, 800,
                        82.0, 56.2,
                        new Transform3d(new Translation3d(0.30, 0.0, 0.50),
                                        new Rotation3d(0, Math.toRadians(-20), 0)));
        public static final CameraConfig kRightCamera = new CameraConfig("limelight-right", "Limelight 2", 320, 240,
                        62.5, 48.9,
                        new Transform3d(new Translation3d(0.0, -0.30, 0.50),
                                        new Rotation3d(0, Math.toRadians(-20), Math.toRadians(-90))));
        public static final CameraConfig[] kCameras = { kFrontCamera, kRightCamera };

        /* Simulated vision: how a camera's view is turned into a pose measurement. */
        public static final int kSimMinTagsForPose = 2; // the real robot also needs more than one tag
        public static final double kSimLatencySeconds = 0.03;
        public static final double kSimTranslationNoiseMetersPerMeter = 0.02; // grows with tag distance
        public static final double kSimRotationNoiseRadians = 0.0; // MegaTag2 takes the gyro heading

        public static final double kMaxTagDistance = 5.0;

        /** The cameras and noise handed to the robot-independent {@link VisionSimulation}. */
        public static final List<VisionSimulation.Camera> kSimCameras = Arrays.stream(kCameras)
                        .map(camera -> new VisionSimulation.Camera(camera.name(), camera.robotToCamera(),
                                        camera.horizontalFovDegrees(), camera.verticalFovDegrees()))
                        .toList();
        // Same trust as the real robot's MegaTag2 measurements (see SwerveUtils).
        public static final VisionSimulation.Config kSimConfig = new VisionSimulation.Config(kSimMinTagsForPose,
                        kSimLatencySeconds, kSimTranslationNoiseMetersPerMeter, kSimRotationNoiseRadians,
                        kMaxTagDistance, VecBuilder.fill(.7, .7, 9999999));
        public static final boolean kEnableVisionLogging = true;

        public static final double kYawRate = 0.0;
        public static final double kPitch = 0.0;
        public static final double kPitchRate = 0.0;
        public static final double kRoll = 0.0;
        public static final double kRollRate = 0.0;

        public static final double kDriveP = 0; 
        public static final double kDriveI= 0; 
        public static final double kDriveD = 0; 

        public static final double kRotationP = 0; 
        public static final double kRotationI = 0; 
        public static final double kRotationD = 0; 

        public static final double kWantedDistanceFromTag = 1; // in meters
        public static final  double kWantedRelativeToTagAngle = 0;

        
        public static final double kVisionTranslationStdDev = 0.5;
        public static final double kVisionRotationStdDev = 9999999;

}
