package frc.robot.Constants;

import com.ctre.phoenix6.configs.Slot0Configs;

import edu.wpi.first.math.geometry.Translation2d;

public class TurretConstants {

    public static final class SlotConfigs {
        public static final class slot0configs {
            public static final double kP = 0.1;
            public static final double kI = 0;
            public static final double kD = 0;
            public static final double kS = 0.05;
            public static final Slot0Configs slot0Configs = new Slot0Configs().withKP(kP).withKI(kI).withKD(kD);
        }
    }

    public static final class RotationLimits {
        public static final double kMaxTurretRotationSpeed = 0.5; // in motor output percentage
        public static final double kMinTurretRotationSpeed = -kMaxTurretRotationSpeed;
    }

    public static final class FieldConstants { // All the field constants are currently copied off the GreenBlitz 2026
                                               // FieldConstnats. // in meters
        public static final Translation2d kHubMiddle = new Translation2d(4.62, 4.03);
    }

    public static class Encoder {
        public static final double EncoderValuePerRotation = 360;
    }
}
