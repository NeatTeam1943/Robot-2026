// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.Simulation;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants.SimulationConstants;

/**
 * Connects a real TalonFX object to a {@link MotorPhysics} model.
 *
 * <p>
 * Every cycle it reads the voltage the TalonFX wants to output, runs the
 * physics, and writes the resulting position and velocity back into the
 * TalonFX's simulated sensors. Robot code therefore reads "real" sensor values
 * without knowing it is in simulation.
 */
public final class TalonMotorSimulation {

    private final TalonFX mMotor;
    private final TalonFXSimState mMotorSimState;
    private final MotorPhysics mMotorPhysics;
    private double mAppliedVoltage;
    private boolean mWasEnabled;

    /**
     * @param motor           the TalonFX to simulate
     * @param gearbox         the motor type (e.g. DCMotor.getFalcon500(1))
     * @param gearRatio       motor rotations per mechanism rotation
     * @param inertia         mechanism inertia in kg*m^2
     * @param currentLimit    stator current limit in amps
     * @param minimumPosition lower hard stop in radians
     * @param maximumPosition upper hard stop in radians
     * @param orientation     which direction of rotation counts as positive for
     *                        this motor's mounting
     */
    public TalonMotorSimulation(TalonFX motor, DCMotor gearbox, double gearRatio, double inertia,
            double currentLimit, double minimumPosition, double maximumPosition,
            ChassisReference orientation) {
        mMotor = motor;
        mMotorSimState = motor.getSimState();
        mMotorSimState.Orientation = orientation;
        mMotorPhysics = new MotorPhysics(gearbox, gearRatio, inertia, currentLimit,
                minimumPosition, maximumPosition);
        mMotorPhysics.setCoast(isCoast(mMotor));
        writeSensors();
    }

    /** For a subsystem's simulationPeriodic method. */
    public void update() {
        readOutput();
        // Several small physics steps per robot loop give a smoother, more accurate result.
        for (int step = 0; step < SimulationConstants.kSubstepCount; step++) {
            updatePhysics(SimulationConstants.kSubstepPeriodSeconds);
        }
        writeSensors();
    }

    /*
     * Swerve uses these three phases (read, physics, write) separately so it can
     * update all four modules together.
     */

    /** Phase 1: read the voltage the TalonFX wants to apply. */
    public void readOutput() {
        mMotorSimState.setSupplyVoltage(RobotController.getBatteryVoltage());
        // Follow the real motor's brake/coast setting; it is re-read when the robot is enabled.
        if (DriverStation.isEnabled() && !mWasEnabled) {
            mMotorPhysics.setCoast(isCoast(mMotor));
        }
        mWasEnabled = DriverStation.isEnabled();
        // A disabled robot applies no voltage.
        mAppliedVoltage = DriverStation.isEnabled() ? mMotorSimState.getMotorVoltage() : 0;
    }

    /** Phase 2: advance the physics by one step. */
    public void updatePhysics(double periodSeconds) {
        mMotorPhysics.update(mAppliedVoltage, periodSeconds);
    }

    /** Phase 3: write the simulated position and velocity back to the TalonFX. */
    public void writeSensors() {
        mMotorSimState.setRawRotorPosition(mMotorPhysics.getRotorPositionRotations());
        mMotorSimState.setRotorVelocity(mMotorPhysics.getRotorVelocityRps());
    }

    /** Makes the mechanism hold still while the commanded voltage is below this. */
    public void setHoldVoltage(double volts) {
        mMotorPhysics.setHoldVoltage(volts);
    }

    /** The voltage the controller applied during the last read (0 while the robot is disabled). */
    public double getAppliedVoltage() {
        return mAppliedVoltage;
    }

    /** Mechanism position in radians. */
    public double getPositionRadians() {
        return mMotorPhysics.getPositionRadians();
    }

    /** Mechanism velocity in radians per second. */
    public double getVelocityRadiansPerSecond() {
        return mMotorPhysics.getVelocityRadiansPerSecond();
    }

    /** Motor-side position in rotations. */
    public double getRotorPositionRotations() {
        return mMotorPhysics.getRotorPositionRotations();
    }

    /** Motor-side velocity in rotations per second. */
    public double getRotorVelocityRps() {
        return mMotorPhysics.getRotorVelocityRps();
    }

    /** Current drawn from the battery, in amps. */
    public double getSupplyCurrentAmps() {
        return mMotorPhysics.getSupplyCurrentAmps();
    }

    /** True if the TalonFX is configured to coast (rather than brake) when its output is zero. */
    public static boolean isCoast(TalonFX motor) {
        MotorOutputConfigs configs = new MotorOutputConfigs();
        motor.getConfigurator().refresh(configs);
        return configs.NeutralMode == NeutralModeValue.Coast;
    }
}
