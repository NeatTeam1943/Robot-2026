package frc.robot.Subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.TurretSimulationConstants;
import frc.robot.IO.MotorIO;
import frc.robot.IO.MotorIOInputsAutoLogged;
import frc.robot.IO.SwitchIO;
import frc.robot.IO.SwitchIOInputsAutoLogged;
import frc.robot.RobotMap;
import frc.robot.Utils.Simulation.FuelSimulation.Collider;
import frc.robot.Utils.Simulation.SubmodelPose;
import frc.robot.Utils.Simulation.SubmodelPose.Axis;

public class StaticTurret extends SubsystemBase {

    private final MotorIO mMotorIO;
    private final SwitchIO mResetSwitchIO;
    private final MotorIOInputsAutoLogged mMotorInputs = new MotorIOInputsAutoLogged();
    private final SwitchIOInputsAutoLogged mResetSwitchInputs = new SwitchIOInputsAutoLogged();
    private boolean mLastAtBase;

    public StaticTurret(MotorIO motorIO, SwitchIO resetSwitchIO) {
        mMotorIO = motorIO;
        mResetSwitchIO = resetSwitchIO;
        updateInputs();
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
        Logger.recordOutput("Turret/CommandedSpeed", speed);
        mMotorIO.setDutyCycle(speed);
    }

    public void setTargetAngle(double targetAngle) {
        targetAngle = convertToValidAngle(targetAngle);
        mMotorIO.setMotionMagicPosition(targetAngle);
    }

    public double getPositionInDegrees() {
        return mMotorInputs.rotorPositionRotations * 3;
    }

    public boolean isAtBase() {
        return mResetSwitchInputs.value;
    }

    static double convertToValidAngle(double angle) {
        return MathUtil.clamp(angle, RobotMap.TurretMap.kMinTurretRotationDegrees,
                RobotMap.TurretMap.kMaxTurretRotationDegrees);
    }

    public void setEncoderValue(double angle) {
        mMotorIO.setPosition(angle);
    }

    public void resetEncoder() {
        setEncoderValue(0);
    }

    private void updateInputs() {
        mMotorIO.updateInputs(mMotorInputs);
        mResetSwitchIO.updateInputs(mResetSwitchInputs);
        Logger.processInputs("Turret/Motor", mMotorInputs);
        Logger.processInputs("Turret/ResetSwitch", mResetSwitchInputs);
    }

    @Override
    public void periodic() {
        updateInputs();
        if (isAtBase() && !mLastAtBase) {
            resetEncoder();
        }
        mLastAtBase = isAtBase();

        Logger.recordOutput(DashboardConstants.TurretConstants.kEncoderValueKey, getPositionInDegrees());
        Logger.recordOutput(DashboardConstants.TurretConstants.kMotorSpeedValueKey,
                mMotorInputs.appliedVolts / SimulationConstants.kNominalVoltage);
    }

    /* ---------------------------- Simulation ---------------------------- */

    /** Battery current drawn by the turret motor, in amps. */
    public double getSupplyCurrentAmps() {
        return mMotorInputs.supplyCurrentAmps;
    }

    /**
     * How far the turret has turned from home, as a counter-clockwise angle from the
     * robot's front (radians). The turret turns to the right, so this is negative.
     * Both the 3D model and the direction shots leave in use it.
     */
    public double getSimulationAngleRadians() {
        return -mMotorInputs.rotorPositionRotations / TurretSimulationConstants.kGearRatio * 2 * Math.PI;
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
