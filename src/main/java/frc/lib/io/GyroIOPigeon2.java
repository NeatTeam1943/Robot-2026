// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

/** The Pigeon 2 gyro. The simulator drives the same object through its sim state. */
public class GyroIOPigeon2 implements GyroIO {

    private final Pigeon2 mGyro;
    private final StatusSignal<Angle> mYaw;
    private final StatusSignal<AngularVelocity> mYawVelocity;

    public GyroIOPigeon2(int pigeonId, double mountingAngleDegrees) {
        mGyro = new Pigeon2(pigeonId);
        mGyro.reset();
        Pigeon2Configuration config = new Pigeon2Configuration();
        config.MountPose.MountPoseYaw = mountingAngleDegrees;
        mGyro.getConfigurator().apply(config);
        mGyro.setYaw(0);
        mYaw = mGyro.getYaw();
        mYawVelocity = mGyro.getAngularVelocityZWorld();
        BaseStatusSignal.setUpdateFrequencyForAll(100.0, mYaw, mYawVelocity);
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(mYaw, mYawVelocity).isOK();
        inputs.yawDegrees = mYaw.getValueAsDouble();
        inputs.yawVelocityDegreesPerSecond = mYawVelocity.getValueAsDouble();
    }

    /** For the simulation, which writes the simulated yaw into the Pigeon's sim state. */
    public Pigeon2 getPigeon() {
        return mGyro;
    }
}
