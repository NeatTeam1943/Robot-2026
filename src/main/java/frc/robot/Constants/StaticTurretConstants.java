package frc.robot.Constants;

import com.ctre.phoenix6.configs.Slot0Configs;

import edu.wpi.first.math.geometry.Translation2d;

public class StaticTurretConstants {

    public static final double kMagicNumber = 39.13375796178344;

    public static final class SlotConfigsConstants {
        public static final class Slot0configsConstants {
            // SlotConfigs are all set in input/output Units. in dutyCycle/Rps it would be
            // Number/Rps
            public static final double kP = 0.01;
            public static final double kI = 0;
            public static final double kD = 0;
            public static final double kS = 0.005;
            public static final double kV = 0.005;
            public static final double kA = 0.001;
            public static final Slot0Configs kSlot0Configs = new Slot0Configs().withKP(kP).withKI(kI).withKD(kD)
                    .withKV(kV).withKA(kA);
        }
    }

    public static final class RotationLimitsConstants {
        public static final double kMaxTurretRotationSpeed = 0.5; // in motor output percentage
        public static final double kMinTurretRotationSpeed = -kMaxTurretRotationSpeed;
    }

    public static final class FieldConstants { // all the current field related constants are taken from the 2026
                                               // GreenBlitz Code. // In meters
        public static final double kDegreesInCircle = 360;
        public static final Translation2d kHubMiddle = new Translation2d(4.62, 4.03);
    }

    public static final class AutoAimConstants {
        // Turret offset from robot center (in meters)
        // X offset: distance from robot center to turret in the X direction
        // Y offset: distance from robot center to turret in the Y direction
        public static final double kTurretOffsetX = 0.0; // TODO: Measure and update with actual turret offset if even
                                                         // needed
        public static final double kTurretOffsetY = 0.0; // TODO: Measure and update with actual turret offset if even
                                                         // needed
        public static final Translation2d kTurretOffset = new Translation2d(kTurretOffsetX, kTurretOffsetY);
    }

}
