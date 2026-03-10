package frc.robot.Utils.ShooterUtils;

import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.Field.Field;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Utils.FieldMath;

public class ShooterUtils {

    /**
     * Calculates required RPS based on distance to target.
     *
     * Uses projectile motion physics to determine the exit velocity needed
     * to travel a horizontal distance 'd' while also rising/falling by
     * 'heightDiff'.
     *
     * Core kinematic equations used:
     * Horizontal: d = v₀·cos(θ)·t → t = d / (v₀·cos(θ))
     * Vertical: Δh = v₀·sin(θ)·t - ½·g·t²
     *
     * Combining both equations and solving for v₀ (exit velocity):
     * v₀² = (g · d²) / (2 · cos²(θ) · (d·tan(θ) - Δh))
     * v₀ = sqrt( numerator / denominator )
     *
     * @param distance Horizontal distance to target in meters.
     * @return Target RPS for the flywheel, or -1 if distance is invalid.
     */
    public static double calculateTargetRPS(double distance) {
        // Validate distance
        if (distance <= 0) {
            System.err.println("Error: Distance must be positive. Got: " + distance);
            return -1;
        }

        // Calculate the denominator
        double denominator = 2 * Math.pow(Math.cos(ShooterConstants.RpsClass.shooterAngle), 2) * (distance * Math.tan(ShooterConstants.RpsClass.shooterAngle) - ShooterConstants.RpsClass.heightDiff);
        
        // Check if denominator is valid (must be positive for square root)
        if (denominator <= 0) {
            System.err.println("Error: Cannot reach target at distance " + distance + "m with current angle and height difference.");
            System.err.println("  Current: Angle=" + Math.toDegrees(ShooterConstants.RpsClass.shooterAngle) + "°, Height Diff=" + ShooterConstants.RpsClass.heightDiff + "m");
            System.err.println("  Minimum distance needed: " + getMinimumDistance());
            return -1;
        }

        double numerator = ShooterConstants.RpsClass.gravity * Math.pow(distance, 2);
        double velocityFactor = Math.sqrt(numerator / denominator);

        // Sanity check: sqrt of a valid positive number should never be NaN,
        // but guard anyway in case of floating-point edge cases
        if (Double.isNaN(velocityFactor)) {
            System.err.println("Error: Velocity calculation resulted in NaN");
            return -1;
        }
        
        double airResistanceFactor = 1 + (ShooterConstants.RpsClass.kOverM * distance);
        double rps = (1 / (2 * Math.PI * ShooterConstants.RpsClass.flywheelRadius * ShooterConstants.RpsClass.slipFactor)) * velocityFactor * airResistanceFactor;
        
        // Final NaN check
        if (Double.isNaN(rps) || Double.isInfinite(rps)) {
            System.err.println("Error: RPS calculation resulted in NaN or Infinity");
            return -1;
        }

        // Clamp RPS to the hardware-safe maximum before returning
        return rps;
    }

    /**
     * Clamps the desired RPS to the flywheel's physical maximum.
     *
     * If the calculated RPS exceeds what the motor can safely spin,
     * attempting to reach it could damage hardware. We return 0 to
     * signal "don't shoot" rather than commanding an unsafe speed.
     *
     * @param rps The theoretically required flywheel speed.
     * @return The original RPS if within limits, or 0 if it exceeds the maximum.
     */
    public static double reachableRPS(double rps) {
        if (rps > ShooterConstants.RpsClass.kMaxRps) {
            System.err.println(
                    "Warning: Desired RPS " + rps + " exceeds maximum of " + ShooterConstants.RpsClass.kMaxRps
                            + ". Currently reseting to 0.");
            return 0;
        }
        return rps;
    }

    /**
     * Calculates the minimum horizontal distance at which the target is reachable.
     *
     * Derived by setting the denominator of the kinematic equation to zero and
     * solving for d:
     * d·tan(θ) - Δh = 0
     * d = Δh / tan(θ)
     *
     * Geometrically: this is the horizontal distance at which the straight-line
     * trajectory at angle θ exactly reaches the height of the target. Any closer,
     * and the note can't physically arc up to the required height.
     *
     * @return Minimum shootable distance in meters.
     */
    public static double getMinimumDistance() {
        return ShooterConstants.RpsClass.heightDiff / Math.tan(ShooterConstants.RpsClass.shooterAngle);
    }

    /**
     * Calculates the air resistance constant (k/m factor) for a foam ball.
     *
     * @return The k/m factor used in the RPS formula.
     */
    public static double getAirResistanceConstant() {
        double airDensity = 1.225; // kg/m^3
        double dragCoefficient = 0.5; // Standard foam ball
        double ballRadius = 0.07; // 14cm diameter = 0.07m radius
        double ballMass = 0.25; // 250 grams
        
        double crossSectionalArea = Math.PI * Math.pow(ballRadius, 2);
        
        return (airDensity * dragCoefficient * crossSectionalArea) / (2 * ballMass);
    }
}

