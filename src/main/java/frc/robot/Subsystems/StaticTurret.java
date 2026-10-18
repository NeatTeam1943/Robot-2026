package frc.robot.Subsystems;

import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;

import com.ctre.phoenix6.sim.ChassisReference;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Utils.Simulation.TalonMotorSimulation;
import frc.robot.Constants.SimulationConstants.TurretSimulationConstants;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.Utils.Simulation.FuelSimulation.Collider;
import frc.robot.Utils.Simulation.SubmodelPose;
import frc.robot.Utils.Simulation.SubmodelPose.Axis;
import edu.wpi.first.math.geometry.Translation3d;

import java.io.Closeable;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicExpoDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotMap;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.StaticTurretConstants;

public class StaticTurret extends SubsystemBase implements Closeable {

    /* Simulation */
    private TalonMotorSimulation mMotorSimulation;
    private DIOSim mSwitchSimulation;

    private TalonFX mMotor;
    private DigitalInput mResetSwitch;
    private boolean mLastAtBase;

    public StaticTurret() {
        mMotor = new TalonFX(RobotMap.TurretMap.kMotorPort);
        NeutralModeUtils.setBrake(mMotor);
        mResetSwitch = new DigitalInput(RobotMap.TurretMap.kResetSwitchPort);

        mMotor.getConfigurator().apply(StaticTurretConstants.SlotConfigsConstants.Slot0configsConstants.kSlot0Configs);

        mMotor.getConfigurator().apply(RobotMap.TurretMap.feedbackConfigs);
        mLastAtBase = isAtBase();

        if (RobotBase.isSimulation()) {
            initializeSimulation();
        }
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
        SmartDashboard.putNumber("Turret Speed:", speed);
        SmartDashboard.putBoolean("IsAtBase:", isAtBase());
        SmartDashboard.putNumber("Turret pos:", getPositionInDegrees());
        mMotor.setControl(new DutyCycleOut(speed));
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

    /* ---------------------------- Simulation ---------------------------- */

    /** Simulates the turret between its home position and its far hard stop. */
    private void initializeSimulation() {
        mMotorSimulation = new TalonMotorSimulation(mMotor, DCMotor.getFalcon500(1),
                TurretSimulationConstants.kGearRatio, TurretSimulationConstants.kInertia,
                TurretSimulationConstants.kCurrentLimitAmps,
                TurretSimulationConstants.kMinimumAngleRadians, TurretSimulationConstants.kMaximumAngleRadians,
                ChassisReference.CounterClockwise_Positive);
        mSwitchSimulation = new DIOSim(mResetSwitch);
        // Pivot values are published so they can be tuned live against the 3D model.
        updateSimulationSwitch();
    }

    @Override
    public void simulationPeriodic() {
        if (mMotorSimulation == null) {
            return;
        }
        mMotorSimulation.update();
        updateSimulationSwitch();
    }

    /** The reset switch is pressed whenever the turret is (nearly) at home. */
    private void updateSimulationSwitch() {
        mSwitchSimulation
                .setValue(mMotorSimulation.getPositionRadians() <= TurretSimulationConstants.kHomeToleranceRadians);
    }

    /** Battery current drawn by the simulated turret motor, in amps. */
    public double getSimulationCurrentDraw() {
        return mMotorSimulation != null ? mMotorSimulation.getSupplyCurrentAmps() : 0;
    }

    /**
     * How far the turret has turned from home, as a counter-clockwise angle from the
     * robot's front (radians). The turret turns to the right, so this is negative.
     * Both the 3D model and the direction shots leave in use it.
     */
    public double getSimulationAngleRadians() {
        return mMotorSimulation != null ? -mMotorSimulation.getPositionRadians() : 0;
    }

    /** Pose of the turret model: it turns about its pivot. See {@link SubmodelPose} to tune where. */
    public Pose3d getSimulationComponentPose() {
        return SubmodelPose.rotating("Turret", TurretSimulationConstants.kZeroedPosition,
                TurretSimulationConstants.kPivot, Axis.Z, getSimulationAngleRadians());
    }

    /** The turret and shooter as a box that fuel bounces off. It turns with the turret. */
    public Collider getSimulationCollider() {
        return new Collider(TurretSimulationConstants.kPivot.getX(), TurretSimulationConstants.kPivot.getY(),
                TurretSimulationConstants.kColliderHalfLength, TurretSimulationConstants.kColliderHalfWidth,
                getSimulationAngleRadians(), TurretSimulationConstants.kColliderMinHeight,
                TurretSimulationConstants.kColliderMaxHeight);
    }
}
