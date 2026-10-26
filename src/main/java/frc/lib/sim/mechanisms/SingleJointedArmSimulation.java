// Adapted from GreenBlitz 4590's 2026 robot code (https://github.com/GreenBlitz/Reeeebuilt2026-RobotCode),
// which is released under the WPILib BSD license.

package frc.lib.sim.mechanisms;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/** A mechanism that swings between two hard stops (turret, intake arm, climber). */
public class SingleJointedArmSimulation implements MechanismSimulation {

    /** Gravity is not simulated, so the arm length does not matter. */
    private static final double kArmLengthMeters = 1.0;

    private final SingleJointedArmSim mSimulation;
    private final double mGearRatio;

    /**
     * @param gearRatio       motor rotations per mechanism rotation
     * @param inertia         mechanism inertia in kg*m^2
     * @param minimumRadians  lower hard stop
     * @param maximumRadians  upper hard stop
     * @param startingRadians where the mechanism starts
     */
    public SingleJointedArmSimulation(DCMotor gearbox, double gearRatio, double inertia, double minimumRadians,
            double maximumRadians, double startingRadians) {
        mSimulation = new SingleJointedArmSim(gearbox, gearRatio, inertia, kArmLengthMeters, minimumRadians,
                maximumRadians, false, startingRadians);
        mGearRatio = gearRatio;
    }

    @Override
    public double getGearRatio() {
        return mGearRatio;
    }

    @Override
    public double getPositionRadians() {
        return mSimulation.getAngleRads();
    }

    @Override
    public double getVelocityRadPerSec() {
        return mSimulation.getVelocityRadPerSec();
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
}
