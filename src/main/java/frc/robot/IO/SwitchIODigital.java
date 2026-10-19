// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.IO;

import edu.wpi.first.wpilibj.DigitalInput;

/** A switch wired to a roboRIO digital input. */
public class SwitchIODigital implements SwitchIO {

    private final DigitalInput mInput;

    public SwitchIODigital(int port) {
        mInput = new DigitalInput(port);
    }

    @Override
    public void updateInputs(SwitchIOInputs inputs) {
        inputs.value = mInput.get();
    }
}
