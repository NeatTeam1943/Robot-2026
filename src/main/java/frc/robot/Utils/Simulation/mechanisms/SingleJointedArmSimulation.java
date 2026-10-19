// Adapted from GreenBlitz 4590's 2026 robot code (https://github.com/GreenBlitz/Reeeebuilt2026-RobotCode),
// which is released under the WPILib BSD license.

package frc.robot.Utils.Simulation.mechanisms;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/** A mechanism that swings between two hard stops (turret, intake arm, climber). */
public class SingleJointedArmSimulation implements WPILibMechanismSimulation {

	private final SingleJointedArmSim singleJointedArmSimulation;
	private final double gearRatio;

	public SingleJointedArmSimulation(SingleJointedArmSim singleJointedArmSimulation, double gearRatio) {
		this.singleJointedArmSimulation = singleJointedArmSimulation;
		this.gearRatio = gearRatio;
	}

	/**
	 * Gravity is not simulated, so the arm length does not matter.
	 *
	 * @param gearRatio       motor rotations per mechanism rotation
	 * @param inertia         mechanism inertia in kg*m^2
	 * @param minimumRadians  lower hard stop
	 * @param maximumRadians  upper hard stop
	 * @param startingRadians where the mechanism starts
	 */
	public SingleJointedArmSimulation(
		DCMotor gearbox,
		double gearRatio,
		double inertia,
		double minimumRadians,
		double maximumRadians,
		double startingRadians
	) {
		this(new SingleJointedArmSim(gearbox, gearRatio, inertia, 1.0, minimumRadians, maximumRadians, false, startingRadians), gearRatio);
	}

	@Override
	public Rotation2d getMechanismPosition() {
		return Rotation2d.fromRadians(singleJointedArmSimulation.getAngleRads());
	}

	@Override
	public Rotation2d getMechanismVelocityAnglesPerSecond() {
		return Rotation2d.fromRadians(singleJointedArmSimulation.getVelocityRadPerSec());
	}

	@Override
	public double getCurrentDrawAmps() {
		return singleJointedArmSimulation.getCurrentDrawAmps();
	}

	@Override
	public void setInputVoltage(double voltage) {
		singleJointedArmSimulation.setInputVoltage(voltage);
	}

	@Override
	public void updateMotor(double periodSeconds) {
		singleJointedArmSimulation.update(periodSeconds);
	}

	@Override
	public double getGearRatio() {
		return gearRatio;
	}

}
