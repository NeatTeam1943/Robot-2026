package frc.robot.Subsystems;

import java.io.Closeable;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DutyCycle;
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

    public double manualPID(double speed) {
        double target = 0;
        if (speed > 0) {
            target = 90;
        } else {
            target = 0;
        }
        speed = speed * (Math.abs(target - getPositionInDegrees()) / 90) / 1.0;
        if (speed < 0.1 && speed > 0) {
            speed = 0.1;
        } else if (speed > -0.1 && speed < 0) {
            speed = -0.1;
        }
        return speed;
    }

    public void rotateTurret(double speed) {
        mMotor.set(speed);
    }

    public void rotateTurretWithLimit(double speed) {
        if ((speed < 0 && (!isAtBase() && getPositionInDegrees() > 0))
                || (speed > 0 && (getPositionInDegrees() < 90.0))) {
            mMotor.set(manualPID(speed));
        } else {
            mMotor.set(0);
        }
        SmartDashboard.putNumber("Turret Speed", speed);
        // if (speed < 0) {
        // if (!isAtBase() && getPositionInDegrees() > 0) {
        // SmartDashboard.putNumber("Turret pos:", getPositionInDegrees());
        // SmartDashboard.putString("If state:", "if");
        // mMotor.set(speed > 0 ? 0 : speed);
        // }
        // } else if (speed > 0) {
        // if (getPositionInDegrees() < 90.0) {
        // SmartDashboard.putNumber("Turret pos:", getPositionInDegrees());
        // SmartDashboard.putString("If state:", "ifelse");
        // mMotor.set(speed < 0 ? 0 : speed);
        // }
        // } else {
        // SmartDashboard.putNumber("Turret pos:", getPositionInDegrees());
        // SmartDashboard.putString("If state:", "else");
        // mMotor.set(0);
        // }
    }

    public void setTargetAngle(double targetAngle) {
        targetAngle = convertToValidAngle(targetAngle);
        mMotor.setControl(new MotionMagicExpoDutyCycle(0).withPosition(targetAngle));
    }

    public double getPositionInDegrees() {
        return mMotor.getRotorPosition().getValueAsDouble() * 3;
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

    public void resetEncoder() {
        setEncoderValue(0);
    }

    @Override
    public void periodic() {
        if (isAtBase() && !mLastAtBase) {
            resetEncoder();
        }
        mLastAtBase = isAtBase();

        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kEncoderValueKey, getPositionInDegrees());
        SmartDashboard.putNumber(DashboardConstants.TurretConstants.kMotorSpeedValueKey, mMotor.get());
        SmartDashboard.putBoolean("IsAtBase:", isAtBase());
    }

    @Override
    public void close() {
        mMotor.close();
        mResetSwitch.close();
    }
}
