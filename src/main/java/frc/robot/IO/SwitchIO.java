// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.IO;

import org.littletonrobotics.junction.AutoLog;

/** Hardware boundary for one digital switch (limit switch, photo switch, magnet switch). */
public interface SwitchIO {

    @AutoLog
    public static class SwitchIOInputs {
        /** The raw reading of the digital input. */
        public boolean value = false;
    }

    default void updateInputs(SwitchIOInputs inputs) {
    }
}
