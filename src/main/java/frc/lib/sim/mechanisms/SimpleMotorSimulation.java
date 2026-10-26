// Adapted from GreenBlitz 4590's 2026 robot code (https://github.com/GreenBlitz/Reeeebuilt2026-RobotCode),
// which is released under the WPILib BSD license.

package frc.lib.sim.mechanisms;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** A motor that turns freely, with no hard stops (rollers, wheels, flywheels). */
public class SimpleMotorSimulation implements MechanismSimulation {

    private final DCMotorSim mSimulation;

    /**
     * @param gearbox   the motor type, already multiplied by the motor count
     * @param gearRatio motor rotations per mechanism rotation
     * @param inertia   mechanism inertia in kg*m^2
     */
    public SimpleMotorSimulation(DCMotor gearbox, double gearRatio, double inertia) {
        mSimulation = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, inertia, gearRatio), gearbox);
    }

    @Override
    public double getGearRatio() {
        return mSimulation.getGearing();
    }

    @Override
    public double getPositionRadians() {
        return mSimulation.getAngularPositionRad();
    }

    @Override
    public double getVelocityRadPerSec() {
        return mSimulation.getAngularVelocityRadPerSec();
    }

    @Override
    public double getCurrentDrawAmps() {
        return mSimulation.getCurrentDrawAmps();
    }

    @Override
    public void update(double volts, double periodSeconds) {
        mSimulation.setInputVoltage(volts);
        mSimulation.update(periodSeconds);
    }

    @Override
    public void loseSpeed(double fraction) {
        mSimulation.setAngularVelocity(mSimulation.getAngularVelocityRadPerSec() * (1 - fraction));
    }
}
