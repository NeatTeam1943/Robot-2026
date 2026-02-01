package frc.robot.Utils.ShooterUtils.SpeedCalculators;

import java.util.function.DoubleSupplier;

import frc.robot.Utils.ShooterUtils.SpeedCalculator;

public class SpeedBySupplierCalculator implements SpeedCalculator {
    private DoubleSupplier mSupplier;
    
    public SpeedBySupplierCalculator(DoubleSupplier supplier) {
        mSupplier = supplier;

    }

    public double calculate() {
        return mSupplier.getAsDouble();
    }

}
