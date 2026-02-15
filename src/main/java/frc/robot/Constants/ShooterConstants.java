// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Constants;

import com.ctre.phoenix6.configs.Slot0Configs;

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

    }
}
