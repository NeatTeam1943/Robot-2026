// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Constants;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.InvertedValue;

/** Add your docs here. */
public class ShooterConstants {

    public static class Tolerance {
        public static final double kFeedForward = 0.05;
    }

    public static class SlotConfigs {
        public static final double kP = 0.1; // An error of 1 rotation results in 2.4 V output
        public static final double kI = 1; // no output for integrated error
        public static final double kD = 0.11; // A velocity of 1 rps results in 0.1 V output
        public static final Slot0Configs slot0Configs = new Slot0Configs().withKP(kP).withKI(kI).withKD(kD);
        public static final MotorOutputConfigs motorOutputConfigs = new MotorOutputConfigs()
                .withInverted(InvertedValue.Clockwise_Positive);
        public static final double kAtPositionCheckThreshold = 2; //TODO : sort of a threshold for a AtTargetCheck.
    }

    public static class VelocityConfigs {
        public static final double kStartingVelocity = 0;

    }

    public static final class RpsClass {
        public static final double gravity = 9.81; // m/s^2
        public static final double heightDiff = 1.41; // Target height - Shooter height in meters
        public static final double shooterAngle = Math.toRadians(70); // Fixed shooter angle in radians
        public static final double flywheelRadius = 0.0381; // 2-inch radius in meters
        public static final double slipFactor = 1; // 0.5 for single wheel + hood, ~0.95 for dual wheel
        public static final double kOverM = 0.02; // Air resistance constant - tune via testing
        public static final double secPerMin = 60.0; // Seconds per minute for RPS to RPM conversion
        public static final double practicalRpsFactor = 3; // Multiply by 3 to convert from theoretical to practical RPS
                                                           // based on testing
        public static final double kMaxRps = 100; // Set this to the maximum RPS your shooter can achieve for validation
                                                  // TODO: needs calibration

    }
}
