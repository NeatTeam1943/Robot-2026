package frc.robot.Utils.ShooterUtils;

import frc.robot.Constants.ShooterConstants;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;

public class ShooterUtils {

    /**
     * Calculates required flywheel RPS from horizontal hub distance.
     *
     * Uses linear interpolation between characterized distance/RPS pairs in
     * {@link ShooterConstants.RpsClass#kLookupDistancesMeters} and
     * {@link ShooterConstants.RpsClass#kLookupRps}. Tune those arrays from
     * on-field testing — the old pure-physics model barely changed RPS between
     * nearby distances (e.g. 1.9 m vs 2.1 m).
     *
     * @param distance Horizontal distance to the hub in meters.
     * @return Target RPS for the flywheel, or -1 if distance is invalid.
     */
    public static double calculateTargetRPS(SpeedByTagSupplier speedByTagSupplier) {
        double distance = FieldMath.distanceToHub(speedByTagSupplier.getRobotPose());

        if (distance <= 0) {
            System.err.println("Error: Distance must be positive. Got: " + distance);
            return -1;
        }

        double[] distances = ShooterConstants.RpsClass.kLookupDistancesMeters;
        double[] rpsValues = ShooterConstants.RpsClass.kLookupRps;

        if (distances.length != rpsValues.length || distances.length == 0) {
            System.err.println("Error: Shooter lookup table is misconfigured");
            return -1;
        }

        double rps = interpolateLookup(distance, distances, rpsValues);

        if (Double.isNaN(rps) || Double.isInfinite(rps)) {
            System.err.println("Error: RPS calculation resulted in NaN or Infinity");
            return -1;
        }

        return rps;
    }
   
    public static double calculateTargetRPS(Double distance) {

        if (distance <= 0) {
            System.err.println("Error: Distance must be positive. Got: " + distance);
            return -1;
        }

        double[] distances = ShooterConstants.RpsClass.kLookupDistancesMeters;
        double[] rpsValues = ShooterConstants.RpsClass.kLookupRps;

        if (distances.length != rpsValues.length || distances.length == 0) {
            System.err.println("Error: Shooter lookup table is misconfigured");
            return -1;
        }

        double rps = interpolateLookup(distance, distances, rpsValues);

        if (Double.isNaN(rps) || Double.isInfinite(rps)) {
            System.err.println("Error: RPS calculation resulted in NaN or Infinity");
            return -1;
        }

        return rps;
    }

    /**
     * Linearly interpolates RPS between characterized distance points.
     * Below the first point or above the last point, extrapolates using the
     * nearest segment slope.
     */
    private static double interpolateLookup(double distance, double[] distances, double[] rpsValues) {
        if (distance <= distances[0]) {
            return extrapolateBelow(distance, distances, rpsValues);
        }

        if (distance >= distances[distances.length - 1]) {
            return extrapolateAbove(distance, distances, rpsValues);
        }

        for (int i = 0; i < distances.length - 1; i++) {
            if (distance >= distances[i] && distance <= distances[i + 1]) {
                double segmentRatio = (distance - distances[i]) / (distances[i + 1] - distances[i]);
                return rpsValues[i] + segmentRatio * (rpsValues[i + 1] - rpsValues[i]);
            }
        }

        return rpsValues[rpsValues.length - 1];
    }

    private static double extrapolateBelow(double distance, double[] distances, double[] rpsValues) {
        double slope = (rpsValues[1] - rpsValues[0]) / (distances[1] - distances[0]);
        return rpsValues[0] + slope * (distance - distances[0]);
    }

    private static double extrapolateAbove(double distance, double[] distances, double[] rpsValues) {
        int last = distances.length - 1;
        double slope = (rpsValues[last] - rpsValues[last - 1]) / (distances[last] - distances[last - 1]);
        return rpsValues[last] + slope * (distance - distances[last]);
    }

    /**
     * Minimum horizontal distance for the fixed-angle physics model.
     * Useful when validating whether a shot is geometrically possible.
     */
    public static double getMinimumDistance() {
        return ShooterConstants.RpsClass.heightDiff / Math.tan(ShooterConstants.RpsClass.shooterAngle);
    }
}
