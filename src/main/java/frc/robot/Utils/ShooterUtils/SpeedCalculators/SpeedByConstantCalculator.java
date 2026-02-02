package frc.robot.Utils.ShooterUtils.SpeedCalculators;

import frc.robot.Utils.ShooterUtils.SpeedCalculator;

public class SpeedByConstantCalculator implements SpeedCalculator{
    private double mConstantSpeed;

    public SpeedByConstantCalculator(double constantSpeed) {
        mConstantSpeed = constantSpeed;
        
    }

    public double calculate() {
        return mConstantSpeed;
    }

}
