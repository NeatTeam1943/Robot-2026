// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import java.util.function.BooleanSupplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.DigitalInput;

/**
 * One digital switch (limit switch, photo switch, magnet switch): either wired to a roboRIO digital
 * input, or simulated with a reading taken from the simulated world.
 */
public class SwitchIO implements AutoCloseable {

    private final BooleanSupplier mValue;
    private final DigitalInput mInput; // null for a simulated switch

    private SwitchIO(BooleanSupplier value, DigitalInput input) {
        mValue = value;
        mInput = input;
    }

    /** A switch wired to a roboRIO digital input. */
    public static SwitchIO digital(int port) {
        DigitalInput input = new DigitalInput(port);
        return new SwitchIO(input::get, input);
    }

    /** A simulated switch whose reading comes from the simulated world. */
    public static SwitchIO simulated(BooleanSupplier value) {
        return new SwitchIO(value, null);
    }

    /** The raw reading of the digital input. */
    public boolean get() {
        return mValue.getAsBoolean();
    }

    /** Records this switch's reading to the log under {@code prefix}. */
    public void log(String prefix) {
        Logger.recordOutput(prefix, get());
    }

    /** Releases the digital input (tests that rebuild a subsystem need the port back). */
    @Override
    public void close() {
        if (mInput != null) {
            mInput.close();
        }
    }
}
