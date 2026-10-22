// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.sim.mechanisms.MechanismSimulation;

/**
 * A simulated TalonFX. The Phoenix control loops still run on the (simulated) TalonFX, and a
 * WPILib {@link MechanismSimulation} turns the voltage they apply into motion, which is written
 * back into the TalonFX's sim state before the sensors are read.
 */
public class MotorIOTalonFXSim extends MotorIOTalonFX {

    private final TalonFXSimState mSimState;
    private final MechanismSimulation mMechanism;
    private final double mGearRatio; // motor rotations per mechanism rotation
    private final List<TalonFXSimState> mFollowers = new ArrayList<>();
    private double mAppliedVolts;

    /**
     * @param motor       the TalonFX to simulate
     * @param mechanism   the physics of what it drives
     * @param gearRatio   motor rotations per mechanism rotation
     * @param orientation which direction of rotation counts as positive
     */
    public MotorIOTalonFXSim(TalonFX motor, MechanismSimulation mechanism, double gearRatio,
            ChassisReference orientation) {
        super(motor);
        mSimState = motor.getSimState();
        mSimState.Orientation = orientation;
        mMechanism = mechanism;
        mGearRatio = gearRatio;
        writeSensors();
    }

    /** Mirrors this motor's motion onto a follower TalonFX (e.g. an opposed shooter motor). */
    public MotorIOTalonFXSim withFollower(TalonFX follower, ChassisReference orientation) {
        TalonFXSimState followerState = follower.getSimState();
        followerState.Orientation = orientation;
        mFollowers.add(followerState);
        writeSensors();
        return this;
    }

    @Override
    public void updateInputs(MotorIOInputs inputs) {
        mSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        // A disabled robot applies no voltage.
        mAppliedVolts = DriverStation.isEnabled() ? mSimState.getMotorVoltage() : 0;
        mMechanism.setInputVoltage(mAppliedVolts);
        mMechanism.updateMotor(TimedRobot.kDefaultPeriod);
        writeSensors();
        super.updateInputs(inputs);
        inputs.connected = true;
        inputs.appliedVolts = mAppliedVolts;
        inputs.supplyCurrentAmps = mMechanism.getCurrentDrawAmps();
    }

    private void writeSensors() {
        double rotorPosition = getRotorPositionRotations();
        double rotorVelocity = mMechanism.getMechanismVelocityAnglesPerSecond().getRadians() * mGearRatio / (2 * Math.PI);
        mSimState.setRawRotorPosition(rotorPosition);
        mSimState.setRotorVelocity(rotorVelocity);
        for (TalonFXSimState follower : mFollowers) {
            follower.setSupplyVoltage(RobotController.getBatteryVoltage());
            follower.setRawRotorPosition(rotorPosition);
            follower.setRotorVelocity(rotorVelocity);
        }
    }

    @Override
    public void applySimulatedSpeedLoss(double fraction) {
        mMechanism.loseSpeed(fraction);
    }

    /** Mechanism position in radians, for simulated switches and 3D poses. */
    public double getPositionRadians() {
        return mMechanism.getMechanismPosition().getRadians();
    }

    /** Motor-side position in rotations. */
    public double getRotorPositionRotations() {
        return mMechanism.getMechanismPosition().getRadians() * mGearRatio / (2 * Math.PI);
    }
}
