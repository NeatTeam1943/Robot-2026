package frc.robot.Subsystems;

import java.io.Closeable;

import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;

import ManagedDevices.Motors.ManagedTalonFX;
import ManagedDevices.Switches.ManagedDigitalInput;
import Managers.ComponentRegistry;
import Managers.ComponentRegistry.Axis;
import Managers.ComponentRegistry.RotationAxis;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.TurretConstants.TurretSimConstants;

public class Turret extends SubsystemBase implements Closeable {

    private TalonFX mMotor;
    private DigitalInput mResetSwitch;
    private boolean mLastAtBase;

    public Turret() {
        mMotor = new ManagedTalonFX(RobotMap.TurretMap.kMotorPort, "TurretMotor").withSim();
        mResetSwitch = new ManagedDigitalInput(RobotMap.TurretMap.kResetSwitchPort, "TurretResetSwitch").withSim();

        mMotor.getConfigurator().apply(TurretConstants.SlotConfigsConstants.Slot0configsConstants.kSlot0Configs);

        mMotor.getConfigurator().apply(RobotMap.TurretMap.feedbackConfigs);
        mLastAtBase = isAtBase();

        ComponentRegistry.getInstance().addRotating(TurretSimConstants.kTurretAxis,
                () -> Units.rotationsToRadians(mMotor.getPosition().getValueAsDouble()),
                TurretSimConstants.kTurretRotationAxis); // Component 1
    }

    public void rotateTurret(double speed) {
        mMotor.set(speed);
    }

    public void setTargetAngle(double targetAngle) {
        targetAngle = convertToValidAngle(targetAngle) * TurretConstants.kMagicNumber;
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
    }

    @Override
    public void close() {
        mMotor.close();
        mResetSwitch.close();
    }
}
