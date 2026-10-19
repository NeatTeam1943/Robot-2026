// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.IO;

import java.util.function.BooleanSupplier;

/** A simulated switch whose reading comes from the simulated world. */
public class SwitchIOSim implements SwitchIO {

    private final BooleanSupplier mValue;

    public SwitchIOSim(BooleanSupplier value) {
        mValue = value;
    }

    @Override
    public void updateInputs(SwitchIOInputs inputs) {
        inputs.value = mValue.getAsBoolean();
    }
}
