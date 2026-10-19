// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

/** Puts a motor in brake mode (it resists turning when its output is zero) without changing its other settings. */
public final class NeutralModeUtils {
    private NeutralModeUtils() {
    }

    /** Brake mode for a TalonFX. Keeps its inversion and other output settings. */
    public static void setBrake(TalonFX motor) {
        MotorOutputConfigs configs = new MotorOutputConfigs();
        motor.getConfigurator().refresh(configs);
        configs.NeutralMode = NeutralModeValue.Brake;
        motor.getConfigurator().apply(configs);
    }

    /** Brake mode for a SPARK MAX. Leaves its other parameters as they are. */
    public static void setBrake(SparkMax motor) {
        motor.configure(new SparkMaxConfig().idleMode(IdleMode.kBrake), ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters);
    }

    /** True if the TalonFX is configured to coast (rather than brake) when its output is zero. */
    public static boolean isCoast(TalonFX motor) {
        MotorOutputConfigs configs = new MotorOutputConfigs();
        motor.getConfigurator().refresh(configs);
        return configs.NeutralMode == NeutralModeValue.Coast;
    }
}
