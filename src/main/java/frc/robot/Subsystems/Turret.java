package frc.robot.Subsystems;

import java.io.Closeable;

import com.ctre.phoenix6.controls.MotionMagicDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.controls.MotionMagicExpoTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicExpoVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.TurretConstants;

public class Turret extends SubsystemBase implements Closeable {

    private TalonFX mMotor;
    private DigitalInput mResetSwitch;
    private boolean mLastAtBase;

    public Turret() {
        mMotor = new TalonFX(RobotMap.TurretMap.kMotorPort);
        mResetSwitch = new DigitalInput(RobotMap.TurretMap.kResetSwitchPort);

        mMotor.getConfigurator().apply(TurretConstants.SlotConfigsConstants.Slot0configsConstants.kSlot0Configs);

        mMotor.getConfigurator().apply(RobotMap.TurretMap.feedbackConfigs);
        mLastAtBase = isAtBase();
    }

    public void rotateTurret(double speed) {
        mMotor.set(speed);
    }

    public void setTargetAngle(double targetAngle) {
        System.out.println("Before: " + targetAngle);
        targetAngle = convertToValidAngle(targetAngle) * 39.13375796178344;
        System.out.println("After: " + targetAngle);
        mMotor.setControl(new MotionMagicExpoDutyCycle(0).withPosition(targetAngle));
    }

    public double getPositionInDegrees() {
        return mMotor.getRotorPosition().getValueAsDouble();
    }

    public boolean isAtBase() {
        return mResetSwitch.get();
    }

    static double convertToValidAngle(double angle) {
        return MathUtil.clamp(angle, RobotMap.TurretMap.kMinTurretRotationDegrees,
            RobotMap.TurretMap.kMaxTurretRotationDegrees);
    }

    public void setEncoderValue(double angle) {
        mMotor.setPosition(angle);
    }

    void resetEncoder() {
        setEncoderValue(0);
    }

    @Override
    public void periodic() {

        if (isAtBase() && !mLastAtBase) {
            resetEncoder();
        }
        mLastAtBase = isAtBase();

         
        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kEncoderValue, getPositionInDegrees());
        // System.out.println(RobotMap.TurretMap.feedbackConfigs);
        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kMotorSpeedValue, mMotor.get());
    }

    @Override
    public void close() {
        mMotor.close();
        mResetSwitch.close();
    }
}
