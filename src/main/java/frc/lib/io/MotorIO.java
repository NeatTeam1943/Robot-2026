// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware boundary for one motor. A subsystem only talks to this interface, so the
 * same subsystem code runs on the robot, in the simulator, when replaying a log and against a
 * hand-driven fake in unit tests. The default methods do nothing, which is what the replay
 * implementation is (see {@link #kNone}).
 */
public interface MotorIO {

    /** Empty IO, used when replaying a log (the inputs come from the log instead). */
    MotorIO kNone = new MotorIO() {
    };

    @AutoLog
    public static class MotorIOInputs {
        public boolean connected = false;
        /** Mechanism position in rotations (after the controller's sensor-to-mechanism ratio). */
        public double positionRotations = 0.0;
        /** Motor-side position in rotations. */
        public double rotorPositionRotations = 0.0;
        /** Motor-side velocity in rotations per second. */
        public double velocityRps = 0.0;
        public double appliedVolts = 0.0;
        public double supplyCurrentAmps = 0.0;
    }

    /** Reads the sensors into {@code inputs}. */
    default void updateInputs(MotorIOInputs inputs) {
    }

    /** Percent output, -1 to 1. */
    default void setDutyCycle(double dutyCycle) {
    }

    /** Closed-loop motion-magic move to a mechanism position in rotations. */
    default void setMotionMagicPosition(double rotations) {
    }

    /** Closed-loop velocity in rotor rotations per second, with a feed forward in volts. */
    default void setVelocity(double rps, double feedForwardVolts) {
    }

    /** Overwrites the controller's position, e.g. when a limit switch re-zeroes it. */
    default void setPosition(double rotations) {
    }

    /** Simulation only: slows the motor by this fraction of its speed (e.g. a game piece leaving a flywheel takes speed with it). */
    default void applySimulatedSpeedLoss(double fraction) {
    }
}
