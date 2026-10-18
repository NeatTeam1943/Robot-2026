package frc.robot.Subsystems.Swerve;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.lib.math.Conversions;
import frc.lib.util.SwerveModuleConstants;
import frc.robot.Constants.SwerveConstants;

public class SwerveModule {
    public int mModuleNumber;
    private Rotation2d mAngleOffset;
    private TalonFX mAngleMotor;
    private TalonFX mDriveMotor;
    private CANcoder mAngleEncoder;

    private final SimpleMotorFeedforward mDriveFeedForward = new SimpleMotorFeedforward(SwerveConstants.kDriveKS,
            SwerveConstants.kDriveKV, SwerveConstants.kDriveKA);

    /* drive motor control requests */
    @SuppressWarnings("unused")
    private final DutyCycleOut driveDutyCycle = new DutyCycleOut(0);
    public final VelocityVoltage driveVelocity = new VelocityVoltage(0);

    /* angle motor control requests */
    private final PositionVoltage anglePosition = new PositionVoltage(0);

    public static final SwerveCTREConfigs ctreConfigs = new SwerveCTREConfigs();


    public SwerveModule(int moduleNumber, SwerveModuleConstants moduleConstants) {
        mModuleNumber = moduleNumber;
        mAngleOffset = moduleConstants.angleOffset;

        /* Angle Encoder Config */
        mAngleEncoder = new CANcoder(moduleConstants.cancoderID);
        mAngleEncoder.getConfigurator().apply(ctreConfigs.swerveCANcoderConfig);

        /* Angle Motor Config */
        mAngleMotor = new TalonFX(moduleConstants.angleMotorID);
        mAngleMotor.getConfigurator().apply(ctreConfigs.swerveAngleFXConfig);
        if (RobotBase.isSimulation()) {
            writeSimCANcoder(0, 0);
            mAngleMotor.setPosition(0);
        } else {
            resetToAbsolute();
        }

        /* Drive Motor Config */
        mDriveMotor = new TalonFX(moduleConstants.driveMotorID);
        mDriveMotor.getConfigurator().apply(ctreConfigs.swerveDriveFXConfig);
        mDriveMotor.getConfigurator().setPosition(0.0);
    }

    @SuppressWarnings("deprecation")
    public void setModuleState(SwerveModuleState desiredState) {
        desiredState = SwerveModuleState.optimize(desiredState, getState().angle);
        mAngleMotor.setControl(anglePosition.withPosition(desiredState.angle.getRotations()));
        setSpeed(desiredState);
    }

    private void setSpeed(SwerveModuleState desiredState) {
        driveVelocity.Velocity = Conversions.MPSToRPS(desiredState.speedMetersPerSecond,
                SwerveConstants.kWheelCircumference);
        driveVelocity.FeedForward = mDriveFeedForward.calculate(desiredState.speedMetersPerSecond);
        mDriveMotor.setControl(driveVelocity);

    }

    public Rotation2d getCANcoder() {
        return Rotation2d.fromRotations(mAngleEncoder.getAbsolutePosition().getValueAsDouble());
    }

    public void resetToAbsolute() {
        double absolutePosition = getCANcoder().getRotations() - mAngleOffset.getRotations();
        mAngleMotor.setPosition(absolutePosition);
    }

    public SwerveModuleState getState() {
        double velocity = Conversions.RPSToMPS(mDriveMotor.getVelocity().getValueAsDouble(),
                SwerveConstants.kWheelCircumference);

        Rotation2d angle = Rotation2d.fromRotations(mAngleMotor.getPosition().getValueAsDouble());
        return new SwerveModuleState(velocity, angle);
    }

    public SwerveModulePosition getPosition() {
        double distance = Conversions.rotationsToMeters(mDriveMotor.getPosition().getValueAsDouble(),
                SwerveConstants.kWheelCircumference);
        Rotation2d angle = Rotation2d.fromRotations(mAngleMotor.getPosition().getValueAsDouble());
        return new SwerveModulePosition(distance, angle);
    }

    // SysId Methods
    public void setDriveVoltage(double voltage) {
        mDriveMotor.setVoltage(voltage);
    }

    public void setAngleVoltage(double voltage) {
        mAngleMotor.setVoltage(voltage);
    }

    public double getAngleVelocity() {
        return mAngleMotor.getVelocity().getValueAsDouble();
    }

    public TalonFX getDriveMotor() {
        return mDriveMotor;
    }

    public TalonFX getAngleMotor() {
        return mAngleMotor;
    }
    /** Sensor offset matches the calibrated real CANcoder mounting offset. */
    public void writeSimCANcoder(double angleRotations, double velocityRps) {
        var sim = mAngleEncoder.getSimState();
        sim.setSupplyVoltage(RobotController.getBatteryVoltage());
        sim.setRawPosition(angleRotations + mAngleOffset.getRotations());
        sim.setVelocity(velocityRps);
    }

}
