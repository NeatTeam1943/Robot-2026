package frc.robot.Utils.ShooterUtils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Utils.Math.Field.FieldMath;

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
        // Validate distance — physics breaks down at zero or negative distances
        if (distance <= 0) {
            System.err.println("Error: Distance must be positive. Got: " + distance);
            return -1;
        }

        // --- DENOMINATOR ---
        // From the combined kinematic equation: 2·cos²(θ)·(d·tan(θ) - Δh)
        //
        // cos²(θ) → horizontal component squared; shrinks as angle steepens
        // d·tan(θ) → the height the note WOULD reach at distance d on a straight line
        // d·tan(θ) - Δh → how much extra vertical "room" exists above the height diff
        //
        // If this value is ≤ 0, the target is geometrically unreachable at this angle
        // (the shooter is aimed too shallow to clear the height difference at this
        // distance).
        double denominator = 2 * Math.pow(Math.cos(ShooterConstants.RpsClass.shooterAngle), 2)
                * (distance * Math.tan(ShooterConstants.RpsClass.shooterAngle) - ShooterConstants.RpsClass.heightDiff);

        // Guard: denominator must be positive so the sqrt below is real (not NaN)
        if (denominator <= 0) {
            System.err.println("Error: Cannot reach target at distance " + distance
                    + "m with current angle and height difference.");
            System.err.println("Current: Angle = " + Math.toDegrees(ShooterConstants.RpsClass.shooterAngle)
                    + "°, Height Diff=" + ShooterConstants.RpsClass.heightDiff + "m");
            System.err.println("Minimum distance needed: " + getMinimumDistance());
            return -1;
        }

        // --- NUMERATOR ---
        // From the combined kinematic equation: g · d²
        //
        // g → gravitational acceleration (9.81 m/s²), pulls the note down over time
        // d² → distance squared; farther shots need disproportionately more power
        // because the note is in the air longer and gravity acts for longer
        double numerator = ShooterConstants.RpsClass.gravity * Math.pow(distance, 2);

        // --- EXIT VELOCITY (v₀) ---
        // Solving for v₀ from: v₀² = numerator / denominator
        // → v₀ = sqrt(g · d² / (2·cos²(θ)·(d·tan(θ) - Δh)))
        // This is the ideal exit speed (m/s) needed for a perfect arc in a vacuum.
        double velocityFactor = Math.sqrt(numerator / denominator);

        // Sanity check: sqrt of a valid positive number should never be NaN,
        // but guard anyway in case of floating-point edge cases
        if (Double.isNaN(velocityFactor)) {
            System.err.println("Error: Velocity calculation resulted in NaN");
            return -1;
        }

        // --- AIR RESISTANCE CORRECTION ---
        // Real projectiles slow down due to drag. We approximate this with a linear
        // factor:
        // airResistanceFactor = 1 + (k/m) · d
        //
        // k/m → drag coefficient divided by mass (kOverM); higher = more drag effect
        // d → distance; drag accumulates over the full flight path
        //
        // Multiplying velocityFactor by this factor compensates for the energy lost to
        // air,
        // so the note exits slightly faster than the vacuum calculation suggests.
        double airResistanceFactor = 1 + (ShooterConstants.RpsClass.kOverM * distance);

        // --- CONVERT EXIT VELOCITY → FLYWHEEL RPS ---
        // The flywheel spins the note up to the required exit velocity via friction.
        //
        // flywheelRadius → radius of the flywheel wheel (m); larger radius = more
        // linear
        // speed per rotation, so fewer RPS needed for the same velocity
        // slipFactor → accounts for wheel slip / energy transfer inefficiency
        // (< 1.0 means the note exits slower than ideal, so we need
        // higher RPS to compensate — dividing by slipFactor raises RPS)
        // practicalRpsFactor → empirical tuning multiplier from real-world testing;
        // corrects for factors not captured by the physics model
        //
        // Full formula:
        // v₀ = 2π · r · slip · RPS (linear speed of flywheel surface)
        // RPS = v₀ / (2π · r · slip)
        // RPS = (1 / (2π · r · slip)) · v₀ · airResistance · practicalFactor
        double rps = (1
                / (2 * Math.PI * ShooterConstants.RpsClass.flywheelRadius * ShooterConstants.RpsClass.slipFactor))
                * velocityFactor * airResistanceFactor * ShooterConstants.RpsClass.practicalRpsFactor;

        // Final guard: RPS must be a finite, real number
        if (Double.isNaN(rps) || Double.isInfinite(rps)) {
            System.err.println("Error: RPS calculation resulted in NaN or Infinity");
            return -1;
        }

        // Clamp RPS to the hardware-safe maximum before returning
        return reachableRPS(rps);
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
        // Δh / tan(θ): the horizontal distance where the launch angle's slope
        // exactly equals the rise needed to overcome the height difference
        return ShooterConstants.RpsClass.heightDiff / Math.tan(ShooterConstants.RpsClass.shooterAngle);
    }

    public static Boolean isInValidShootingArea(DriverStation.Alliance alliance , Pose2d botPose){
        if(alliance == DriverStation.Alliance.Red){
            return botPose.getX() > FieldMath.mirrorX(FieldConstants.kAllianceStartLineXValue);
        }
        else{
            return botPose.getX() < FieldConstants.kAllianceStartLineXValue;
        }
        }
}