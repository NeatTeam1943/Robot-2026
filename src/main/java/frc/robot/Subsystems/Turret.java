package frc.robot.Subsystems;

import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.TurretConstants;

public class Turret extends SubsystemBase {

    private TalonFX mMotor;
    private DigitalInput mResetSwitch;

    public Turret() {
        mMotor = new TalonFX(RobotMap.TurretMap.kMotorPort);
        mResetSwitch = new DigitalInput(RobotMap.TurretMap.kResetSwitchPort);

        mMotor.getConfigurator().apply(TurretConstants.SlotConfigsConstants.Slot0configsConstants.kSlot0Configs);

        mMotor.getConfigurator().apply(RobotMap.TurretMap.feedbackConfigs);
    }

    public void rotateTurret(double speed) {
        mMotor.set(speed);
    }

    public void setTargetAngle(double targetAngle) {
        targetAngle = validAngle(targetAngle);
        mMotor.setControl(new MotionMagicExpoTorqueCurrentFOC(0).withPosition(targetAngle));
    }

    public double getPositionInDegrees() {
        return mMotor.getRotorPosition().getValueAsDouble();
    }

    public boolean isAtBase() {
        return mResetSwitch.get();
    }

    private static double validAngle(double angle) {
        return Math.max(Math.min(angle, RobotMap.TurretMap.kMaxTurretRotationDegrees),
                RobotMap.TurretMap.kMinTurretRotationdegrees);
    }

    private void setEncoderValue(double angle) {
        mMotor.setPosition(angle);
    }

    private void resetEncoder() {
        setEncoderValue(0);
    }

    private boolean lastAtBase = false;

    @Override
    public void periodic() {

        if (isAtBase() && !lastAtBase) {
            resetEncoder();
        }
        else if(isAtBase() == false){
            lastAtBase = false;
        }
        else{
            lastAtBase = true;
        }

        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kEncoderValue, getPositionInDegrees());
        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kMotorSpeedValue, mMotor.get());
    }
}
