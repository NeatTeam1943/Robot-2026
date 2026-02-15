package frc.robot.Utils.ShooterUtils.SpeedCalculators;

import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpeedByConstantCalculator implements SpeedSupplier{
    private double mConstantSpeed;

    public SpeedByConstantCalculator(double constantSpeed) {
        mConstantSpeed = constantSpeed;
        
    }

    public double getAsDouble() {
        return mConstantSpeed;
    }

}
