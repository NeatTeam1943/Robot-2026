// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.ShooterUtils;

import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.Field.Field;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Utils.FieldMath;

public class ShooterUtils {

 
    /**
     * Calculates required RPS based on distance to target.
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
        
        // Check for NaN
        if (Double.isNaN(velocityFactor)) {
            System.err.println("Error: Velocity calculation resulted in NaN");
            return -1;
        }
        
        double airResistanceFactor = 1 + (ShooterConstants.RpsClass.kOverM * distance);
        double rps = (1 / (2 * Math.PI * ShooterConstants.RpsClass.flywhellRadius * ShooterConstants.RpsClass.slipFactor)) * velocityFactor * airResistanceFactor;
        
        // Final NaN check
        if (Double.isNaN(rps) || Double.isInfinite(rps)) {
            System.err.println("Error: RPS calculation resulted in NaN or Infinity");
            return -1;
        }
        
        return rps;
    }

    /**
     * Calculates the minimum distance needed to reach the target.
     *
     * @return Minimum distance in meters.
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

