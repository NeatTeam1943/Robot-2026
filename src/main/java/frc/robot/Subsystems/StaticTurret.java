package frc.robot.Subsystems;

import frc.lib.io.SwitchIODigital;
import frc.robot.Constants.StaticTurretConstants;
import frc.lib.sim.mechanisms.SingleJointedArmSimulation;
import frc.lib.io.SwitchIOSim;
import edu.wpi.first.math.system.plant.DCMotor;
import com.ctre.phoenix6.sim.ChassisReference;
import frc.lib.io.MotorIOTalonFX;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.Constants.RobotMode;
import edu.wpi.first.math.geometry.Translation3d;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.TurretSimulationConstants;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIOInputsAutoLogged;
import frc.lib.io.SwitchIO;
import frc.lib.io.SwitchIOInputsAutoLogged;
import frc.robot.RobotMap;
import frc.robot.Utils.Simulation.FuelSimulation.Collider;
import frc.lib.sim.SubmodelPose;
import frc.lib.sim.SubmodelPose.Axis;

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

        Logger.recordOutput("Turret/SimShotHeadingDegrees", Math.toDegrees(getSimulationShotHeadingRadians()));
        Logger.recordOutput("Turret/SimShotStart", getSimulationShotStart());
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

    /** The pivot the 3D model really spins about, which can be tuned live; shots and the collider use it too. */
    private Translation3d getLivePivot() {
        return SubmodelPose.getLivePivot("Turret", TurretSimulationConstants.kPivot);
    }

    /**
     * The direction the turret's front points, counter-clockwise from the robot's front (radians). It is
     * the turret's own front direction at angle 0 plus how far the turret has turned. Shots leave this way.
     */
    public double getSimulationShotHeadingRadians() {
        return TurretSimulationConstants.kFrontDirectionRadians + getSimulationAngleRadians();
    }

    /**
     * Where a shot starts, in the robot frame: just inside the front end of the turret model, at the height
     * of the shooter. It turns with the turret, so the ball then travels out through the front of the model
     * in the direction the turret points.
     */
    public Translation3d getSimulationShotStart() {
        double heading = getSimulationShotHeadingRadians();
        // Tunable live (Simulation/Submodels/Turret/ShotReachMeters): how far the shot starts from the pivot.
        String reachKey = "Simulation/Submodels/Turret/ShotReachMeters";
        double defaultReach = TurretSimulationConstants.kFrontReachMeters
                - TurretSimulationConstants.kShotStartInsideMeters;
        SmartDashboard.setDefaultNumber(reachKey, defaultReach);
        double reach = SmartDashboard.getNumber(reachKey, defaultReach);
        Translation3d pivot = getLivePivot();
        return new Translation3d(pivot.getX() + reach * Math.cos(heading),
                pivot.getY() + reach * Math.sin(heading),
                TurretSimulationConstants.kShotHeightMeters);
    }

    /**
     * The turret and shooter as a solid box that fuel cannot enter, from the axle up to the top of the turret and
     * all the way down to the floor, so no ball can get inside it or under it. It turns with the turret. This is
     * what stops the balls resting on the belts inside the robot too.
     */
    public Collider getSimulationCollider() {
        double heading = getSimulationShotHeadingRadians();
        double forward = TurretSimulationConstants.kColliderCenterForwardMeters;
        Translation3d pivot = getLivePivot();
        return new Collider(pivot.getX() + forward * Math.cos(heading),
                pivot.getY() + forward * Math.sin(heading),
                TurretSimulationConstants.kColliderHalfLength, TurretSimulationConstants.kColliderHalfWidth, heading,
                TurretSimulationConstants.kColliderMinHeight, TurretSimulationConstants.kColliderMaxHeight, true);
    }

    public static StaticTurret create() {
        MotorIO motorIO = MotorIO.kNone;
        SwitchIO resetSwitchIO = SwitchIO.kNone;
        if (!RobotMode.isReplay()) {
            TalonFX motor = new TalonFX(RobotMap.TurretMap.kMotorPort);
            NeutralModeUtils.setBrake(motor);
            motor.getConfigurator()
                    .apply(StaticTurretConstants.SlotConfigsConstants.Slot0configsConstants.kSlot0Configs);
            motor.getConfigurator().apply(RobotMap.TurretMap.feedbackConfigs);

            if (RobotMode.isReal()) {
                motorIO = new MotorIOTalonFX(motor);
                resetSwitchIO = new SwitchIODigital(RobotMap.TurretMap.kResetSwitchPort);
            } else {
                MotorIOTalonFX simMotor = new MotorIOTalonFX(motor).withSimulation(
                        new SingleJointedArmSimulation(DCMotor.getFalcon500(1), TurretSimulationConstants.kGearRatio,
                                TurretSimulationConstants.kInertia, TurretSimulationConstants.kMinimumAngleRadians,
                                TurretSimulationConstants.kMaximumAngleRadians,
                                TurretSimulationConstants.kMinimumAngleRadians),
                        ChassisReference.CounterClockwise_Positive);
                motorIO = simMotor;
                // The reset switch is pressed whenever the turret is (nearly) at home.
                resetSwitchIO = new SwitchIOSim(
                        () -> simMotor.getPositionRadians() <= TurretSimulationConstants.kHomeToleranceRadians);
            }
        }
        return new StaticTurret(motorIO, resetSwitchIO);
    }
}
