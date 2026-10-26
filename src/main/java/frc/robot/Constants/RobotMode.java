// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Constants;

import edu.wpi.first.wpilibj.RobotBase;

/** Which kind of run this is. The robot code picks its IO implementations from this. */
public final class RobotMode {
    private RobotMode() {
    }

    public enum Mode {
        /** Running on a real roboRIO. */
        REAL,
        /** Running the desktop simulator. */
        SIM
    }

    public static final Mode kCurrentMode = RobotBase.isReal() ? Mode.REAL : Mode.SIM;

    public static boolean isReal() {
        return kCurrentMode == Mode.REAL;
    }

    public static boolean isSim() {
        return kCurrentMode == Mode.SIM;
    }
}
