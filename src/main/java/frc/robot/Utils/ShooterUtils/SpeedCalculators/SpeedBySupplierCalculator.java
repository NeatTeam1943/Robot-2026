package frc.robot.Utils.ShooterUtils.SpeedCalculators;

import java.util.function.DoubleSupplier;

import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpeedBySupplierCalculator implements SpeedSupplier {
    private DoubleSupplier mSupplier;
    
    public SpeedBySupplierCalculator(DoubleSupplier supplier) {
        mSupplier = supplier;

    }

    public double getAsDouble() {
        return mSupplier.getAsDouble();
    }

}
