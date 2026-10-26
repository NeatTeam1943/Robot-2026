// Adapted from GreenBlitz 4590's 2026 robot code (https://github.com/GreenBlitz/Reeeebuilt2026-RobotCode),
// which is released under the WPILib BSD license.

package frc.lib.sim.mechanisms;

/**
 * A motor driving a mechanism, simulated with a WPILib physics model. To add a new kind of mechanism
 * (an elevator, a flywheel with a different model, ...) implement the five abstract methods; everything
 * else, including the rotor values a motor controller's sim state wants, is derived from them.
 */
public interface MechanismSimulation {

    /** Motor rotations per mechanism rotation. */
    double getGearRatio();

    /** Mechanism position (after the gearbox) in radians. */
    double getPositionRadians();

    /** Mechanism velocity (after the gearbox) in radians per second. */
    double getVelocityRadPerSec();

    /** Current drawn by the motor during the last update, in amps. */
    double getCurrentDrawAmps();

    /** Applies this voltage to the motor for one time step. */
    void update(double volts, double periodSeconds);

    /** Slows the mechanism by this fraction of its speed right now (a ball leaving a flywheel takes speed with it). */
    default void loseSpeed(double fraction) {
    }

    /** Motor-side position in rotations. */
    default double getRotorPositionRotations() {
        return getPositionRadians() * getGearRatio() / (2 * Math.PI);
    }

    /** Motor-side velocity in rotations per second. */
    default double getRotorVelocityRps() {
        return getVelocityRadPerSec() * getGearRatio() / (2 * Math.PI);
    }
}
