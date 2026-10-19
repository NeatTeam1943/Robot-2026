// Adapted from GreenBlitz 4590's 2026 robot code (https://github.com/GreenBlitz/Reeeebuilt2026-RobotCode),
// which is released under the WPILib BSD license.

package frc.robot.Utils.Simulation.mechanisms;

import edu.wpi.first.math.geometry.Rotation2d;

public interface WPILibMechanismSimulation extends MechanismSimulation {

	@Override
	default Rotation2d getRotorPosition() {
		return getMechanismPosition().times(getGearRatio());
	}

	@Override
	default Rotation2d getRotorVelocityAnglesPerSecond() {
		return getMechanismVelocityAnglesPerSecond().times(getGearRatio());
	}

	/** Motor rotations per mechanism rotation. */
	double getGearRatio();

}
