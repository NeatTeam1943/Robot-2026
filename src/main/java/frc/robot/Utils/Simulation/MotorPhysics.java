// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.Simulation;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.Constants.SimulationConstants;

/**
 * A geared DC motor with back EMF, inertia, current limiting and optional hard
 * stops.
 *
 * <p>
 * All position and velocity values are mechanism-side radians and
 * radians/second (after the gearbox). The "rotor" getters convert back to
 * motor-side rotations, which is what the Phoenix / REV simulated sensors expect.
 *
 * <p>
 * This model does not depend on HAL, so its physics can be tested without
 * hardware (see SimulationPhysicsChecks).
 */
public final class MotorPhysics {

    /* Motor and mechanism parameters (fixed after construction) */
    private final DCMotor mMotor;
    private final double mGearRatio; // motor rotations per mechanism rotation
    private final double mInertia; // kg*m^2, as seen by the mechanism
    private final double mCurrentLimit; // stator current limit in amps
    private final double mMinimumPosition; // lower hard stop in radians
    private final double mMaximumPosition; // upper hard stop in radians

    /** Voltages smaller than this count as "no output" for brake/coast. */
    private static final double kNeutralVoltage = 0.01;

    private boolean mCoast; // false = brake (the default)

    /** Below this speed a held mechanism stays put (rad/s). */
    private static final double kHoldSpeed = 0.5;
    private double mHoldVoltage; // 0 = no holding

    /* Mechanism state (changes every update) */
    private double mPosition; // radians
    private double mVelocity; // radians/second
    private double mSupplyCurrent; // amps drawn from the battery

    /**
     * @param motor           the motor type (e.g. Falcon 500, NEO), already
     *                        multiplied by the motor count if there are several
     * @param gearRatio       motor rotations per mechanism rotation
     * @param inertia         mechanism inertia in kg*m^2
     * @param currentLimit    stator current limit in amps
     * @param minimumPosition lower hard stop in radians (use
     *                        SimulationConstants.kUnboundedMinimum for none)
     * @param maximumPosition upper hard stop in radians (use
     *                        SimulationConstants.kUnboundedMaximum for none)
     */
    public MotorPhysics(DCMotor motor, double gearRatio, double inertia, double currentLimit,
            double minimumPosition, double maximumPosition) {
        mMotor = motor;
        mGearRatio = gearRatio;
        mInertia = inertia;
        mCurrentLimit = currentLimit;
        mMinimumPosition = minimumPosition;
        mMaximumPosition = maximumPosition;
    }

    /**
     * Advances the motor by one time step.
     *
     * @param appliedVoltage the voltage the controller is applying to the motor
     * @param periodSeconds  the length of the step in seconds
     */
    public void update(double appliedVoltage, double periodSeconds) {
        // A mechanism that is held (strong enough to support itself) does not move for a small
        // voltage, such as the small stall command that only fights gravity on a real robot.
        if (Math.abs(appliedVoltage) < mHoldVoltage && Math.abs(mVelocity) < kHoldSpeed) {
            mVelocity = 0;
            mSupplyCurrent = 0;
            return;
        }
        // In coast with no output the motor is disconnected: no braking current, only light friction.
        if (mCoast && Math.abs(appliedVoltage) < kNeutralVoltage) {
            mPosition += mVelocity * periodSeconds;
            mVelocity *= Math.exp(-SimulationConstants.kCoastDampingPerSecond * periodSeconds);
            mSupplyCurrent = 0;
            applyHardStops();
            return;
        }

        // Current the motor would draw right now, clamped to the current limit.
        double statorCurrent = MathUtil.clamp(mMotor.getCurrent(mVelocity * mGearRatio, appliedVoltage),
                -mCurrentLimit, mCurrentLimit);

        // Restrict voltage to the value that produces the permitted current at this
        // speed (back EMF + I*R).
        double effectiveVoltage = mVelocity * mGearRatio / mMotor.KvRadPerSecPerVolt + statorCurrent * mMotor.rOhms;

        // The motor behaves like a first-order system: dv/dt = a*V - b*v
        double accelerationPerVolt = mMotor.KtNMPerAmp * mGearRatio / (mMotor.rOhms * mInertia);
        double backEmfDampingRate = mMotor.KtNMPerAmp * mGearRatio * mGearRatio
                / (mMotor.rOhms * mMotor.KvRadPerSecPerVolt * mInertia);

        // Velocity the mechanism would settle at with this voltage, and how much of
        // the gap to it closes during this step. Solved exactly, so the result stays
        // stable even with large time steps.
        double steadyStateVelocity = accelerationPerVolt * effectiveVoltage / backEmfDampingRate;
        double velocityDecay = Math.exp(-backEmfDampingRate * periodSeconds);

        // Integrate position and velocity analytically over the step.
        mPosition += steadyStateVelocity * periodSeconds
                + (mVelocity - steadyStateVelocity) * (1 - velocityDecay) / backEmfDampingRate;
        mVelocity = steadyStateVelocity + (mVelocity - steadyStateVelocity) * velocityDecay;

        applyHardStops();

        // Only current drawn from the battery counts (regeneration is ignored).
        mSupplyCurrent = Math.max(0, statorCurrent * appliedVoltage / SimulationConstants.kNominalVoltage);
    }

    /** Hard stops: hold the position and stop any velocity pushing into the stop. */
    private void applyHardStops() {
        if (mPosition < mMinimumPosition) {
            mPosition = mMinimumPosition;
            mVelocity = Math.max(0, mVelocity);
        }
        if (mPosition > mMaximumPosition) {
            mPosition = mMaximumPosition;
            mVelocity = Math.min(0, mVelocity);
        }
    }

    /**
     * Makes the mechanism hold still for small voltages, like a strong mechanism with
     * friction: it stays where it is while the commanded voltage is below this.
     */
    public void setHoldVoltage(double volts) {
        mHoldVoltage = volts;
    }

    /**
     * Sets what the motor does when its output is zero: brake (the windings are
     * shorted, so it resists turning) or coast (it spins freely). This should
     * follow the neutral mode configured on the real motor controller.
     */
    public void setCoast(boolean coast) {
        mCoast = coast;
    }

    /** Mechanism position in radians. */
    public double getPositionRadians() {
        return mPosition;
    }

    /** Mechanism velocity in radians per second. */
    public double getVelocityRadiansPerSecond() {
        return mVelocity;
    }

    /** Motor-side (rotor) position in rotations, as a TalonFX reports it. */
    public double getRotorPositionRotations() {
        return mPosition * mGearRatio / (2 * Math.PI);
    }

    /** Motor-side (rotor) velocity in rotations per second. */
    public double getRotorVelocityRps() {
        return mVelocity * mGearRatio / (2 * Math.PI);
    }

    /** Current drawn from the battery during the last update, in amps. */
    public double getSupplyCurrentAmps() {
        return mSupplyCurrent;
    }
}
