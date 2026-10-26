// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.io;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import frc.lib.sim.mechanisms.MechanismSimulation;

/**
 * A TalonFX that has already been configured by the robot's IO factory. Call
 * {@link #withSimulation} to run it against a physics model in the simulator.
 */
public class MotorIOTalonFX implements AutoCloseable {

    private static final double kSignalFrequencyHz = 50.0;

    protected final TalonFX mMotor;

    private final StatusSignal<Angle> mPosition;
    private final StatusSignal<Angle> mRotorPosition;
    private final StatusSignal<AngularVelocity> mVelocity;
    private final StatusSignal<Voltage> mAppliedVolts;
    private final StatusSignal<Current> mSupplyCurrent;

    private final DutyCycleOut mDutyCycle = new DutyCycleOut(0);
    private final MotionMagicExpoDutyCycle mMotionMagic = new MotionMagicExpoDutyCycle(0);
    private final VelocityVoltage mVelocityControl = new VelocityVoltage(0);

    // Simulation only; mMechanism stays null on the real robot.
    private TalonFXSimState mSimState;
    private MechanismSimulation mMechanism;
    private final List<TalonFXSimState> mFollowers = new ArrayList<>();
    private double mSimAppliedVolts;
    private boolean mConnected;

    public MotorIOTalonFX(TalonFX motor) {
        mMotor = motor;
        mPosition = motor.getPosition();
        mRotorPosition = motor.getRotorPosition();
        mVelocity = motor.getVelocity();
        mAppliedVolts = motor.getMotorVoltage();
        mSupplyCurrent = motor.getSupplyCurrent();
        BaseStatusSignal.setUpdateFrequencyForAll(kSignalFrequencyHz, mPosition, mRotorPosition, mVelocity,
                mAppliedVolts, mSupplyCurrent);
    }

    /**
     * Simulates this motor: the Phoenix control loops still run on the (simulated)
     * TalonFX, and a
     * WPILib {@link MechanismSimulation} turns the voltage they apply into motion,
     * which is written
     * back into the TalonFX's sim state before the sensors are read.
     *
     * @param mechanism   the physics of what it drives (it also knows the gear
     *                    ratio)
     * @param orientation which direction of rotation counts as positive
     */
    public MotorIOTalonFX withSimulation(MechanismSimulation mechanism, ChassisReference orientation) {
        mSimState = mMotor.getSimState();
        mSimState.Orientation = orientation;
        mMechanism = mechanism;
        writeSensors();
        return this;
    }

    /**
     * Simulation only: mirrors this motor's motion onto a follower TalonFX (e.g. an
     * opposed shooter motor).
     */
    public MotorIOTalonFX withFollower(TalonFX follower, ChassisReference orientation) {
        TalonFXSimState followerState = follower.getSimState();
        followerState.Orientation = orientation;
        mFollowers.add(followerState);
        writeSensors();
        return this;
    }

    /** Call once per loop: steps the simulation (if any) and refreshes the sensors. */
    public void update() {
        if (mMechanism != null) {
            stepSimulation();
        }
        mConnected = BaseStatusSignal
                .refreshAll(mPosition, mRotorPosition, mVelocity, mAppliedVolts, mSupplyCurrent).isOK();
    }

    /** A simulated motor has no real status signals to be unhealthy, so it is always connected. */
    public boolean isConnected() {
        return mMechanism != null || mConnected;
    }

    /** Mechanism position in rotations (after the controller's sensor-to-mechanism ratio). */
    public double getPositionRotations() {
        return mPosition.getValueAsDouble();
    }

    /** Motor-side position in rotations. */
    public double getRotorPositionRotations() {
        return mRotorPosition.getValueAsDouble();
    }

    /** Motor-side velocity in rotations per second. */
    public double getVelocityRps() {
        return mVelocity.getValueAsDouble();
    }

    public double getAppliedVolts() {
        return mMechanism != null ? mSimAppliedVolts : mAppliedVolts.getValueAsDouble();
    }

    public double getSupplyCurrentAmps() {
        return mMechanism != null ? mMechanism.getCurrentDrawAmps() : mSupplyCurrent.getValueAsDouble();
    }

    /** Records this motor's readings to the log under {@code prefix}. */
    public void log(String prefix) {
        Logger.recordOutput(prefix + "/Connected", isConnected());
        Logger.recordOutput(prefix + "/PositionRotations", getPositionRotations());
        Logger.recordOutput(prefix + "/RotorPositionRotations", getRotorPositionRotations());
        Logger.recordOutput(prefix + "/VelocityRps", getVelocityRps());
        Logger.recordOutput(prefix + "/AppliedVolts", getAppliedVolts());
        Logger.recordOutput(prefix + "/SupplyCurrentAmps", getSupplyCurrentAmps());
    }

    /**
     * Feeds the voltage the (simulated) TalonFX applies into the physics model and
     * writes the result back.
     */
    private void stepSimulation() {
        mSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        // A disabled robot applies no voltage.
        mSimAppliedVolts = DriverStation.isEnabled() ? mSimState.getMotorVoltage() : 0;
        mMechanism.update(mSimAppliedVolts, TimedRobot.kDefaultPeriod);
        writeSensors();
    }

    private void writeSensors() {
        double rotorPosition = mMechanism.getRotorPositionRotations();
        double rotorVelocity = mMechanism.getRotorVelocityRps();
        mSimState.setRawRotorPosition(rotorPosition);
        mSimState.setRotorVelocity(rotorVelocity);
        for (TalonFXSimState follower : mFollowers) {
            follower.setSupplyVoltage(RobotController.getBatteryVoltage());
            follower.setRawRotorPosition(rotorPosition);
            follower.setRotorVelocity(rotorVelocity);
        }
    }

    public void applySimulatedSpeedLoss(double fraction) {
        if (mMechanism != null) {
            mMechanism.loseSpeed(fraction);
        }
    }

    /**
     * Simulation only: mechanism position in radians, for simulated switches and 3D
     * poses.
     */
    public double getPositionRadians() {
        return mMechanism.getPositionRadians();
    }

    public void setDutyCycle(double dutyCycle) {
        mMotor.setControl(mDutyCycle.withOutput(dutyCycle));
    }

    public void setMotionMagicPosition(double rotations) {
        mMotor.setControl(mMotionMagic.withPosition(rotations));
    }

    public void setVelocity(double rps, double feedForwardVolts) {
        mMotor.setControl(mVelocityControl.withVelocity(rps).withFeedForward(feedForwardVolts));
    }

    public void setPosition(double rotations) {
        mMotor.setPosition(rotations);
    }

    /** Releases the device (tests that rebuild a subsystem need the CAN ID back). */
    @Override
    public void close() {
        mMotor.close();
    }
}
