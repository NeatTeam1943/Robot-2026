package frc.robot.Constants;

import edu.wpi.first.math.geometry.Translation2d;

public class TurretConstants {

    public static final class PIDConstants {
        public static final double kXyP = 0.0367;
        public static final double kXyI = 0;
        public static final double kXyD = 0;

        public static final double kXyAngleThreshold = 1;
    }

    public static final class SlotConfigs{
        public static final double kFF = 0.05;
    }

    public static final class RotationLimits{
        public static final double kMaxTurretRotationSpeed = 0.5;
        public static final double kMinTurretRotationSpeed = -kMaxTurretRotationSpeed;
    }

    public static final class FieldConstants { // All the field constants are currently copied off the GreenBlitz 2026 FieldConstnats. // in meters
        public static final Translation2d kHubMiddle = new Translation2d(4.62, 4.03); 
    }

    public static class Encoder {
        public static final double EncoderValuePerRotation = 360;
    }
}
