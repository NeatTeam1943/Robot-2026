// Adapted from GreenBlitz 4590's 2026 robot code (https://github.com/GreenBlitz/Reeeebuilt2026-RobotCode),
// which is released under the WPILib BSD license.

package frc.robot.Utils.Simulation.mechanisms;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * A motor driving a mechanism, simulated with a WPILib physics model. Positions and velocities are given for both the
 * mechanism (after the gearbox) and the rotor (the motor itself, which is what motor controllers' sim states expect).
 */
public interface MechanismSimulation {

	Rotation2d getRotorPosition();

	Rotation2d getRotorVelocityAnglesPerSecond();

	Rotation2d getMechanismPosition();

	Rotation2d getMechanismVelocityAnglesPerSecond();

	/** Current drawn by the motor during the last update, in amps. */
	double getCurrentDrawAmps();

	void setInputVoltage(double voltage);

	void updateMotor(double periodSeconds);

}
