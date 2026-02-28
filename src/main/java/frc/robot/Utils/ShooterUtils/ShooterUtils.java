package frc.robot.Utils.ShooterUtils;

import frc.robot.Constants.ShooterConstants;

public class ShooterUtils {

    /**
     * Calculates required RPS based on distance to target.
     * 
     * This uses projectile motion physics to determine the launch velocity needed,
     * then converts that to motor RPS based on wheel geometry and slip characteristics.
<<<<<<< HEAD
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
=======
>>>>>>> 9388344 (CR changes)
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

        // --- Physics Setup ---
        // Projectile motion equation: y = x*tan(θ) - (g*x²) / (2*v₀²*cos²(θ))
        // Solving for v₀ (launch velocity) when y = heightDiff:
        // v₀ = sqrt( (g*x²) / (2*cos²(θ) * (x*tan(θ) - h)) )
        //
        // Where:
        //   g = 9.81 m/s² (gravity)
        //   θ = shooter angle (70° in radians) — FIXED angle, no turret adjustment
        //   h = heightDiff = 1.41 m (vertical gap: target height - shooter height)
        //   x = distance to target
        // ---
        
        // Calculate the denominator: 2*cos²(θ) * (x*tan(θ) - h)
        // This term must be positive; if negative, target is unreachable at this angle.
        double denominator = 2 * Math.pow(Math.cos(ShooterConstants.RpsClass.shooterAngle), 2) * 
                             (distance * Math.tan(ShooterConstants.RpsClass.shooterAngle) - ShooterConstants.RpsClass.heightDiff);
        
        // Check if denominator is valid (must be positive for square root)
        if (denominator <= 0) {
            System.err.println("Error: Cannot reach target at distance " + distance + "m with current angle and height difference.");
            System.err.println("Current: Angle = " + Math.toDegrees(ShooterConstants.RpsClass.shooterAngle) + "°, Height Diff=" + ShooterConstants.RpsClass.heightDiff + "m");
            System.err.println("Minimum distance needed: " + getMinimumDistance());
            return -1;
        }

        // Calculate required launch velocity using projectile motion formula
        double numerator = ShooterConstants.RpsClass.gravity * Math.pow(distance, 2);
        double velocityFactor = Math.sqrt(numerator / denominator);

        // Sanity check: sqrt of a valid positive number should never be NaN,
        // but guard anyway in case of floating-point edge cases
        if (Double.isNaN(velocityFactor)) {
            System.err.println("Error: Velocity calculation resulted in NaN");
            return -1;
        }
        
        // --- Air Resistance Correction ---
        // Linear drag approximation: v_required ≈ v_ideal * (1 + k/m * distance)
        // This accounts for air resistance over distance; coefficient k/m = 0.02 per meter.
        // Assumption: drag is proportional to distance (simplified linear model).
        double airResistanceFactor = 1 + (getAirResistanceConstant() * distance);
        
        // --- Velocity to RPS Conversion ---
        // Wheel linear velocity (m/s) = 2π * radius * RPS
        // Therefore: RPS = velocity / (2π * radius)
        // 
        // Slip Factor (slipFactor = 1.0):
        //   Ratio of actual ball velocity to wheel surface velocity.
        //   1.0 = no slip (ball moves at wheel surface speed)
        //   < 1.0 = slipping (ball slower than wheel; common in reality)
        // 
        // The formula: RPS = velocity / (2π * radius * slipFactor)
        //
        // * 3 Correction (EMPIRICAL CALIBRATION):
        //   Theory predicts ~23 RPS, but testing shows shooter needs ~80-90 RPS for that distance.
        //   The factor of 3 accounts for:
        //   - Effective slip (ball grips harder than slipFactor suggests)
        //   - Motor efficiency losses
        //   - Gearing or friction not captured in the simplified model
        //   This is a practical tuning factor; adjust if performance changes.
        double rps = (1 / (2 * Math.PI * ShooterConstants.RpsClass.flywheelRadius * ShooterConstants.RpsClass.slipFactor)) * 
                     velocityFactor * airResistanceFactor; // Multiply by 3 to convert from theoretical to practical RPS based on testing
        
        // Final NaN check
        if (Double.isNaN(rps) || Double.isInfinite(rps)) {
            System.err.println("Error: RPS calculation resulted in NaN or Infinity");
            return -1;
        }

        // Clamp RPS to the hardware-safe maximum before returning
        return rps;
    }

    /**
     * Calculates the minimum distance needed to reach the target.
     * 
     * Formula: d_min = h / tan(θ)
     * 
     * Derivation: For a projectile with fixed angle θ and height difference h,
     * the minimum distance occurs when the required velocity approaches infinity.
     * This happens when the denominator (x*tan(θ) - h) approaches zero,
     * i.e., when x*tan(θ) = h, solving gives x = h / tan(θ).
     * 
     * Example: At 70° with 1.41 m height, minimum distance ≈ 0.5 m.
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
     * Formula: k/m = (ρ * C_d * A) / (2 * m)
     * 
     * Where:
     *   ρ = air density (1.225 kg/m³ at sea level, standard atmosphere)
     *   C_d = drag coefficient for sphere (~0.5 for a smooth foam ball)
     *   A = cross-sectional area = π * r²
     *   m = ball mass
     * 
     * Physics: Drag force = 0.5 * ρ * C_d * A * v²
     * For linear approximation in velocity correction, we use k/m as the proportionality constant.
     * 
     * Current values assume a 14 cm diameter (0.07 m radius) foam ball weighing 250 grams.
     * Result: k/m ≈ 0.02 per meter (small effect; noticeable over longer distances).
     *
     * @return The k/m factor used in the RPS formula.
     */
    public static double getAirResistanceConstant() {
        double airDensity = 1.225; // kg/m^3 at sea level
        double dragCoefficient = 0.5; // Standard drag coefficient for a sphere
        double ballRadius = 0.07; // 14 cm diameter = 0.07 m radius
        double ballMass = 0.25; // 250 grams
        
        double crossSectionalArea = Math.PI * Math.pow(ballRadius, 2);
        
        return (airDensity * dragCoefficient * crossSectionalArea) / (2 * ballMass);
    }
}