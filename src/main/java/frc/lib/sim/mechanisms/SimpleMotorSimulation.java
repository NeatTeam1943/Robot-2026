// Adapted from GreenBlitz 4590's 2026 robot code (https://github.com/GreenBlitz/Reeeebuilt2026-RobotCode),
// which is released under the WPILib BSD license.

package frc.lib.sim.mechanisms;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** A motor that turns freely, with no hard stops (rollers, wheels). */
public class SimpleMotorSimulation implements WPILibMechanismSimulation {

	private final DCMotorSim motorSimulation;

	public SimpleMotorSimulation(DCMotorSim motorSimulation) {
		this.motorSimulation = motorSimulation;
	}

	/**
	 * @param gearbox   the motor type, already multiplied by the motor count
	 * @param gearRatio motor rotations per mechanism rotation
	 * @param inertia   mechanism inertia in kg*m^2
	 */
	public SimpleMotorSimulation(DCMotor gearbox, double gearRatio, double inertia) {
		this(new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, inertia, gearRatio), gearbox));
	}

	@Override
	public Rotation2d getMechanismPosition() {
		return Rotation2d.fromRadians(motorSimulation.getAngularPositionRad());
	}

	@Override
	public Rotation2d getMechanismVelocityAnglesPerSecond() {
		return Rotation2d.fromRadians(motorSimulation.getAngularVelocityRadPerSec());
	}

	@Override
	public double getCurrentDrawAmps() {
		return motorSimulation.getCurrentDrawAmps();
	}

	@Override
	public void setInputVoltage(double voltage) {
		motorSimulation.setInputVoltage(voltage);
	}

	@Override
	public void updateMotor(double periodSeconds) {
		motorSimulation.update(periodSeconds);
	}

	@Override
	public void loseSpeed(double fraction) {
		motorSimulation.setAngularVelocity(motorSimulation.getAngularVelocityRadPerSec() * (1 - fraction));
	}

	@Override
	public double getGearRatio() {
		return motorSimulation.getGearing();
	}

}
