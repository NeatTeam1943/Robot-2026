package frc.robot.Utils.ShooterUtils.SpeedCalculators;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Utils.ShooterUtils.SpeedCalculator;

public class SpeedByDashboard implements SpeedCalculator {
    private final String mKey;

    public SpeedByDashboard(String key) {
        mKey = key;
        SmartDashboard.putNumber(mKey, 0.0);
    }

    @Override
    public double calculate() {
        return SmartDashboard.getNumber(mKey, 0.0);
    }
}