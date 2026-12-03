// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Constants;

import com.ctre.phoenix6.configs.Slot0Configs;

import Managers.ComponentRegistry.Axis;
import Managers.ComponentRegistry.RotationAxis;

/** Add your docs here. */
public final class IntakeConstants {

    public static final class IntakeMotorConstants {

        public static final class IntakeMotorSpeeds {
            public static final double kIntakeSpeed = 0.5;
        }
    }

    public static final class IntakeAxisConstants {

        public static final double kExtendedAngle = 511.2; // TODO: Tune this value for the extended position of the
                                                           // intake

        public static final class IntakeAxisSpeeds {

            public static final double kIntakeExtensionSpeed = 0.5;
            public static final double kIntakeFoldSpeed = -kIntakeExtensionSpeed;
        }

        public static final class IntakeAxisSimConstants {

            public static final double kX = 0.056;
            public static final double kY = 0;
            public static final double kZ = -0.045;

            public static final Axis IntakeAxisAxis = new Axis(kX, kY, kZ);
            public static final RotationAxis IntakeAxisRotationAxis = RotationAxis.Y;
        }

        public static final class AxisMotorSlotConfigs {

            public static final class SlotConfigs {
                // TODO : Tune these values for the axis motor
                public static final double kP = 0.1;
                public static final double kI = 0.0;
                public static final double kD = 0.0; // previous: 0.11
                public static final double kV = 0; // max velocity of the motor
                public static final double kS = 0; // static gain of the motor
                public static final Slot0Configs slot0Configs = new Slot0Configs().withKP(kP).withKI(kI).withKD(kD)
                        .withKV(kV).withKS(kS);

            }
        }
    }
}
