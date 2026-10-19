// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems.Swerve;

import org.littletonrobotics.junction.AutoLog;

/** Hardware boundary for one swerve module (drive motor, steering motor and CANcoder). */
public interface ModuleIO {

    @AutoLog
    public static class ModuleIOInputs {
        public boolean driveConnected = false;
        public double drivePositionRotations = 0.0;
        public double driveVelocityRps = 0.0;
        public double driveAppliedVolts = 0.0;
        public double driveSupplyCurrentAmps = 0.0;

        public boolean turnConnected = false;
        public double turnPositionRotations = 0.0;
        public double turnVelocityRps = 0.0;
        public double turnAppliedVolts = 0.0;

        /** The CANcoder's absolute position in rotations, before the module's offset is applied. */
        public double cancoderRotations = 0.0;
    }

    default void updateInputs(ModuleIOInputs inputs) {
    }

    /** Closed-loop wheel speed in wheel rotations per second, with a feed forward in volts. */
    default void setDriveVelocity(double wheelRps, double feedForwardVolts) {
    }

    /** Closed-loop steering to an angle in rotations. */
    default void setTurnPosition(double rotations) {
    }

    /** Sets the steering motor's position from the CANcoder, minus the module's mounting offset. */
    default void resetToAbsolute() {
    }
}
