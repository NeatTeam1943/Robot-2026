package frc.robot.Utils;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants.StaticTurretConstants;
import frc.robot.Constants.FieldConstants;

/**
 * Utility class for calculating the optimal turret angle to aim at the hub
 * using geometric calculations.
 * 
 * This calculator uses the law of cosines and consecutive interior angles to
 * determine the angle
 * the turret needs to rotate to aim at the hub middle from any robot position.
 * 
 * Geometric approach:
 * 1. Creates a triangle with three vertices:
 * - Robot center (where we know the position from SwervePoseEstimator)
 * - Turret position (robot center + turret offset)
 * - Hub middle (target position)
 * 
 * 2. Triangle sides:
 * - Side A: Distance from robot center to hub middle
 * - Side B: Distance from turret position to hub middle
 * - Side C: Diagonal distance (constant - the offset from robot center to
 * turret)
 * 
 * 3. Uses law of cosines: C² = A² + B² - 2AB·cos(angle)
 * Rearranged: cos(angle) = (A² + B² - C²) / (2AB)
 * This gives us one angle in the triangle.
 * 
 * 4. Uses consecutive interior angles theorem to calculate the second angle in
 * the triangle,
 * which then gives us the third angle (the turret's required rotation angle).
 */
public class AutoAimCalculator {

    /**
     * Calculates the required turret rotation angle to aim at the hub.
     * 
     * Uses the law of cosines with a triangle formed by:
     * - Robot center position
     * - Turret position (robot center + fixed turret offset)
     * - Hub middle position
     * 
     * @param botPose The current position of the robot center (from
     *                SwervePoseEstimator)
     * @return The turret angle in degrees that aims at the hub middle
     */
    public static double calculateAutoAimAngle(Translation2d botPose) {
        // Get hub middle position
        Translation2d hubMiddle = FieldConstants.getHubMiddle();

        // Calculate turret position: robot center + turret offset (fixed on robot)
        Translation2d turretPosition = botPose.plus(StaticTurretConstants.AutoAimConstants.kTurretOffset);

        // Triangle side A: Distance from robot center to hub middle
        double sideA = botPose.getDistance(hubMiddle);

        // Triangle side B: Distance from turret position to hub middle
        double sideB = turretPosition.getDistance(hubMiddle);

        // Triangle side C: The constant turret offset (diagonal distance from robot
        // center to turret)
        double sideC = StaticTurretConstants.AutoAimConstants.kTurretOffset.getNorm();

        // Apply law of cosines to find the angle at the robot center
        // C² = A² + B² - 2AB·cos(angle)
        // cos(angle) = (A² + B² - C²) / (2AB)
        double cosineAngle = calculateCosineFromLawOfCosines(sideA, sideB, sideC);

        // Clamp to valid range for acos [-1, 1]
        cosineAngle = MathUtil.clamp(cosineAngle, -1.0, 1.0);

        // Get the angle using inverse cosine (result in radians)
        double angleFromLawOfCosines = Math.acos(cosineAngle);

        // Convert to degrees
        double angleInDegrees = Math.toDegrees(angleFromLawOfCosines);

        // Get the direct angle from robot center to hub middle
        Translation2d vectorRobotToHub = hubMiddle.minus(botPose);
        double directAngleToHub = vectorRobotToHub.getAngle().getDegrees();

        // Using consecutive interior angles: the turret's target angle combines
        // the direct angle to hub with the angle offset calculated from the triangle
        double turretTargetAngle = directAngleToHub + angleInDegrees;

        return turretTargetAngle;
    }

    /**
     * Calculates the cosine value for the law of cosines given three sides of a
     * triangle.
     * 
     * Law of cosines: C² = A² + B² - 2AB·cos(angle)
     * Rearranged: cos(angle) = (A² + B² - C²) / (2AB)
     * 
     * @param sideA Distance from robot to hub
     * @param sideB Distance from turret to hub
     * @param sideC The diagonal distance (constant)
     * @return The cosine of the angle between sides A and B
     */
    private static double calculateCosineFromLawOfCosines(double sideA, double sideB, double sideC) {
        // Avoid division by zero
        if (sideA == 0 || sideB == 0) {
            return 0;
        }

        double numerator = (sideA * sideA) + (sideB * sideB) - (sideC * sideC);
        double denominator = 2 * sideA * sideB;

        return numerator / denominator;
    }

    /**
     * Calculates the angle formed in the triangle using the law of cosines.
     * This is useful for debugging and understanding the geometric calculation.
     * 
     * @param sideA First side of the triangle
     * @param sideB Second side of the triangle
     * @param sideC Third side of the triangle (opposite to the angle being
     *              calculated)
     * @return The angle in degrees at the vertex where sides A and B meet
     */
    public static double calculateAngleFromSides(double sideA, double sideB, double sideC) {
        double cosineAngle = calculateCosineFromLawOfCosines(sideA, sideB, sideC);
        cosineAngle = MathUtil.clamp(cosineAngle, -1.0, 1.0);
        return Math.toDegrees(Math.acos(cosineAngle));
    }

}
