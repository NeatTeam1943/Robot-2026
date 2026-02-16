package frc.robot.Utils.ShooterUtils.SpeedCalculators;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpeedByDashboardSupplier implements SpeedSupplier {
    private final String mKey;

    public SpeedByDashboardSupplier(String key) {
        mKey = key;
        SmartDashboard.putNumber(mKey, 0.0);
    }

    @Override
    public double getAsDouble() {
        return SmartDashboard.getNumber(mKey, 0.0);
    }
}