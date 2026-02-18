// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.ShooterUtils;

/** Add your docs here. */
public class ShooterUtils {

    // /**
    // * Calculates required RPM based on distance.
    // *
    // * @param x Horizontal distance to target in meters.
    // * @return Target RPM for the flywheel.
    // */
    // public double calculateTargetRPM(double x) {
    // // --- The Unified Return Line ---
    // final double g = 9.81; // Gravity (m/s^2)
    // final double h = 1.2; // Height diff: (Target Height - Shooter Height) in
    // meters
    // final double theta = Math.toRadians(35); // Your fixed shooter angle in
    // radians
    // final double r = 0.0381; // Flywheel radius in meters (e.g., 2-inch radius)
    // final double eta = 0.5; // Slip Factor (0.5 for single wheel + hood, ~0.95
    // for dual wheel)
    // final double kOverM = 0.02; // Air resistance constant (k/m) - tune this via
    // testing

    // return (60 / (2 * Math.PI * r * eta))
    // * (Math.sqrt((g * Math.pow(x, 2)) / (2 * Math.pow(Math.cos(theta), 2) * (x *
    // Math.tan(theta) - h)))
    // * (1 + (kOverM * x)));
    
    // public double getAirResistanceConstant() {
        //     double rho = 1.225; // Air density
        //     double cd = 0.5; // Drag coefficient for a standard foam ball
        //     double radius = 0.07; // Example: 14cm diameter ball = 0.07m radius
        //     double mass = 0.25; // Example: 250 grams
        
        //     double area = Math.PI * Math.pow(radius, 2);
        
        //     // This returns the k/m factor used in the RPM formula
        //     return (rho * cd * area) / (2 * mass);
        // }
        // } //TODO : change this into a linear regresion function. (this exists so you
        // can copy the formula into a online compiler for easier guessing)
}
