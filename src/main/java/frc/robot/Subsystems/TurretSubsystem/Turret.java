package frc.robot.Subsystems.TurretSubsystem;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;

public class Turret extends SubsystemBase {

    private TalonFX mMotor;

    public Turret() {
        mMotor = new TalonFX(RobotMap.TurretMap.kMotorPort);
    }

    public void rotateTurret(double speed) {
        mMotor.set(speed);
    }

    public double getPosition() {
        return mMotor.getRotorPosition().getValueAsDouble() * RobotMap.TurretMap.kGearRatioToDegrees;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kEncoderValue, getPosition());
        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kMotorSpeedValue, mMotor.get());
    }
}
