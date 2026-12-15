package frc.robot.Constants;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

public final class VisionConstants {
        public static final Transform3d kRobotToLimelightSide = new Transform3d(0.261, 0.32, 0.285,
                        new Rotation3d(0.0, 0.0, 90.0)); // TODO: Needs to

        public static final String[] kCameraNames = {
                        "limelight-front",
                        "limelight-back",
                        "limelight-side"
        };

        public static final double[] kAmbiguityThresholds = {
                        0.7,
                        0.8,
                        0.75
        };

        public static final double kMaxTagDistance = 5.0;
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
