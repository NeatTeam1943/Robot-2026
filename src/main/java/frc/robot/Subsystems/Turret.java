package frc.robot.Subsystems;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;

public class Turret extends SubsystemBase {

    private TalonFX mMotor;
    private DigitalInput mResetSwitch;

    public Turret() {
        mMotor = new TalonFX(RobotMap.TurretMap.kMotorPort);
        mResetSwitch = new DigitalInput(RobotMap.TurretMap.kResetSwitchPort);
    }

    public void rotateTurret(double speed) {
        mMotor.set(speed);
    }

    public double getPosition() {
        return mMotor.getRotorPosition().getValueAsDouble() * RobotMap.TurretMap.kGearRatioToDegrees;
    }

    public boolean isAtBase() {
        return mResetSwitch.get();
    }

    private void setEncoderValue(double value) {
        mMotor.setPosition(value);
    }

    private void resetEncoder() {
        setEncoderValue(0);
    }

    @Override
    public void periodic() {

        if (isAtBase()) {
            resetEncoder();
        }

        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kEncoderValue, getPosition());
        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kMotorSpeedValue, mMotor.get());
    }
}
