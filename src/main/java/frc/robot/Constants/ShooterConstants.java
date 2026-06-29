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
        public static final double kI = 0.1; // no output for integrated error 1
        public static final double kD = 0.11; // A velocity of 1 rps results in 0.1 V output
        public static final Slot0Configs slot0Configs = new Slot0Configs().withKP(kP).withKI(kI).withKD(kD);
        public static final MotorOutputConfigs motorOutputConfigs = new MotorOutputConfigs()
                .withInverted(InvertedValue.CounterClockwise_Positive);
    }

    public static class VelocityConfigs {
        public static final double kStartingVelocity = 0;
        /** Volts per RPS feedforward — tune via sysid. */
        public static final double kVelocityKV = 0.1;
        /** Smooths setpoint changes to reduce velocity oscillation. */
        public static final double kClosedLoopRampPeriod = 0.1;
    }

    public static final class RpsClass {
        public static final double gravity = 9.81; // m/s^2
        public static final double heightDiff = 1.41; // Target height - Shooter height in meters
        public static final double shooterAngle = Math.toRadians(70); // Fixed shooter angle in radians
        public static final double flywheelRadius = 0.0835 / 2; // wheel radius in meters
        public static final double slipFactor = 0.33;
        public static final double secPerMin = 60.0;
        public static final double kMaxRps = 80;
        public static final double kTreshold = 10;

        /**
         * Distance-to-RPS lookup from on-field characterization.
         * Tune these pairs until shots land at each distance, then interpolate between
         * them.
         * All values should stay at or below {@link #kMaxRps}.
         * Distances must be in ascending order.
         */
        public static final double[] kLookupDistancesMeters = {
                1.0, 1.4, 1.5, 2.0, 2.3, 2.5, 3.0, 3.5, 4.0, 4.5
        };
        public static final double[] kLookupRps = {
                 44, 53 ,  55,  56,  57.5, 60.5,  65,  66,  68,  71
        };

        public static double kRpsFormula(double distance) {
            // link to xl :
            // https://1drv.ms/x/c/6601aff3483c1698/IQAEegpGJv_rT4eYjzNaTfibAaolKCWBekOz7btmqJeAR20?e=je0ohy
            return (7.4289 * Math.pow(distance, 3) - 28.158 * Math.pow(distance, 2) + 37.293 * distance + 42.346);
        }
    }
}
