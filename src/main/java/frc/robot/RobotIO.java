// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.function.BooleanSupplier;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.RobotMode;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.SimulationConstants.ClimberSimulationConstants;
import frc.robot.Constants.SimulationConstants.IntakeAxisSimulationConstants;
import frc.robot.Constants.SimulationConstants.RollerSimulationConstants;
import frc.robot.Constants.SimulationConstants.ShooterSimulationConstants;
import frc.robot.Constants.SimulationConstants.TurretSimulationConstants;
import frc.robot.Constants.StaticTurretConstants;
import frc.robot.IO.MotorIO;
import frc.robot.IO.MotorIOSparkMax;
import frc.robot.IO.MotorIOSparkMaxSim;
import frc.robot.IO.MotorIOTalonFX;
import frc.robot.IO.MotorIOTalonFXSim;
import frc.robot.IO.SwitchIO;
import frc.robot.IO.SwitchIODigital;
import frc.robot.IO.SwitchIOSim;
import frc.robot.Subsystems.Climber;
import frc.robot.Subsystems.NeckTransporter;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.StaticTurret;
import frc.robot.Subsystems.StorageTransporter;
import frc.robot.Subsystems.Swerve.GyroIO;
import frc.robot.Subsystems.Swerve.GyroIOPigeon2;
import frc.robot.Subsystems.Swerve.ModuleIO;
import frc.robot.Subsystems.Swerve.ModuleIOTalonFX;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.Swerve.SwerveSimulation;
import frc.robot.Subsystems.intake.Intake;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Utils.NeutralModeUtils;
import frc.robot.Utils.Simulation.mechanisms.SimpleMotorSimulation;
import frc.robot.Utils.Simulation.mechanisms.SingleJointedArmSimulation;

/**
 * The one place that decides which hardware (or simulated hardware) each subsystem gets.
 * On the robot every subsystem gets real IO, in the desktop simulator it gets simulated IO
 * driven by WPILib physics, and when replaying a log it gets empty IO.
 */
public final class RobotIO {
    private RobotIO() {
    }

    /** Empty IO, used when replaying a log (the inputs come from the log instead). */
    private static final MotorIO kNoMotor = new MotorIO() {
    };
    private static final SwitchIO kNoSwitch = new SwitchIO() {
    };

    private static boolean isReal() {
        return RobotMode.kCurrentMode == RobotMode.Mode.REAL;
    }

    private static boolean isSim() {
        return RobotMode.kCurrentMode == RobotMode.Mode.SIM;
    }

    /* ------------------------------ Shooter ------------------------------ */

    public static Shooter shooter() {
        MotorIO motorIO = kNoMotor;
        SwitchIO ballDetectorIO = kNoSwitch;
        if (isReal() || isSim()) {
            TalonFX master = new TalonFX(RobotMap.ShooterMap.kMasterMotorPort);
            TalonFX follower = new TalonFX(RobotMap.ShooterMap.kFollowerMotorPort);

            TalonFXConfiguration config = new TalonFXConfiguration();
            config.Slot0 = ShooterConstants.SlotConfigs.slot0Configs;
            config.MotorOutput = ShooterConstants.SlotConfigs.motorOutputConfigs;
            config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = ShooterConstants.VelocityConfigs.kClosedLoopRampPeriod;
            master.getConfigurator().apply(config);
            follower.setControl(new Follower(master.getDeviceID(), MotorAlignmentValue.Opposed));

            if (isReal()) {
                motorIO = new MotorIOTalonFX(master);
                ballDetectorIO = new SwitchIODigital(RobotMap.ShooterMap.kBallDetectorSwitchPort);
            } else {
                // Master and follower act as one motor with the follower's torque added.
                motorIO = new MotorIOTalonFXSim(master,
                        new SimpleMotorSimulation(DCMotor.getFalcon500(ShooterSimulationConstants.kMotorCount), 1.0,
                                ShooterSimulationConstants.kInertia),
                        1.0, ChassisReference.CounterClockwise_Positive)
                        // The follower is mounted opposed to the master, so its direction is reversed.
                        .withFollower(follower, ChassisReference.Clockwise_Positive);
                // Tick this box on the dashboard to pretend a ball is in the shooter.
                LoggedNetworkBoolean shooterLoaded = new LoggedNetworkBoolean(
                        "/SmartDashboard/" + SimulationKeyConstants.kShooterLoadedKey, false);
                ballDetectorIO = new SwitchIOSim(shooterLoaded::get);
            }
        }
        return new Shooter(motorIO, ballDetectorIO);
    }

    /* ------------------------------ Turret ------------------------------- */

    public static StaticTurret turret() {
        MotorIO motorIO = kNoMotor;
        SwitchIO resetSwitchIO = kNoSwitch;
        if (isReal() || isSim()) {
            TalonFX motor = new TalonFX(RobotMap.TurretMap.kMotorPort);
            NeutralModeUtils.setBrake(motor);
            motor.getConfigurator()
                    .apply(StaticTurretConstants.SlotConfigsConstants.Slot0configsConstants.kSlot0Configs);
            motor.getConfigurator().apply(RobotMap.TurretMap.feedbackConfigs);

            if (isReal()) {
                motorIO = new MotorIOTalonFX(motor);
                resetSwitchIO = new SwitchIODigital(RobotMap.TurretMap.kResetSwitchPort);
            } else {
                MotorIOTalonFXSim simMotor = new MotorIOTalonFXSim(motor,
                        new SingleJointedArmSimulation(DCMotor.getFalcon500(1), TurretSimulationConstants.kGearRatio,
                                TurretSimulationConstants.kInertia, TurretSimulationConstants.kMinimumAngleRadians,
                                TurretSimulationConstants.kMaximumAngleRadians,
                                TurretSimulationConstants.kMinimumAngleRadians),
                        TurretSimulationConstants.kGearRatio, ChassisReference.CounterClockwise_Positive);
                motorIO = simMotor;
                // The reset switch is pressed whenever the turret is (nearly) at home.
                resetSwitchIO = new SwitchIOSim(
                        () -> simMotor.getPositionRadians() <= TurretSimulationConstants.kHomeToleranceRadians);
            }
        }
        return new StaticTurret(motorIO, resetSwitchIO);
    }

    /* ------------------------------ Intake ------------------------------- */

    public static Intake intake() {
        MotorIO motorIO = kNoMotor;
        if (isReal() || isSim()) {
            TalonFX motor = new TalonFX(RobotMap.IntakeMap.intake.kMotorPort);
            NeutralModeUtils.setBrake(motor);
            motorIO = isReal() ? new MotorIOTalonFX(motor) : rollerSim(motor);
        }
        return new Intake(motorIO);
    }

    public static IntakeAxis intakeAxis() {
        MotorIO motorIO = kNoMotor;
        SwitchIO foldedSwitchIO = kNoSwitch;
        if (isReal() || isSim()) {
            TalonFX motor = new TalonFX(RobotMap.IntakeMap.intakeAxis.kAxisPort);
            NeutralModeUtils.setBrake(motor);
            motor.getConfigurator()
                    .apply(IntakeConstants.IntakeAxisConstants.AxisMotorSlotConfigs.SlotConfigs.slot0Configs);
            motor.getConfigurator().apply(RobotMap.IntakeMap.intakeAxis.kIntakeAxisMotorFeedbackConfigs);

            if (isReal()) {
                motorIO = new MotorIOTalonFX(motor);
                foldedSwitchIO = new SwitchIODigital(RobotMap.IntakeMap.intakeAxis.kMagnetSwitchPort);
            } else {
                MotorIOTalonFXSim simMotor = new MotorIOTalonFXSim(motor,
                        new SingleJointedArmSimulation(DCMotor.getFalcon500(1), IntakeAxisSimulationConstants.kGearRatio,
                                IntakeAxisSimulationConstants.kInertia,
                                IntakeAxisSimulationConstants.kMinimumAngleRadians,
                                IntakeAxisSimulationConstants.kMaximumAngleRadians,
                                IntakeAxisSimulationConstants.kMaximumAngleRadians),
                        IntakeAxisSimulationConstants.kGearRatio, ChassisReference.CounterClockwise_Positive);
                motorIO = simMotor;
                // The magnet switch is active-low: it reads false when the intake is folded.
                foldedSwitchIO = new SwitchIOSim(
                        () -> simMotor.getPositionRadians() < -IntakeAxisSimulationConstants.kHomeToleranceRadians);
            }
        }
        return new IntakeAxis(motorIO, foldedSwitchIO);
    }

    /* ------------------------------ Climber ------------------------------ */

    public static Climber climber() {
        MotorIO motorIO = kNoMotor;
        SwitchIO limitSwitchIO = kNoSwitch;
        if (isReal() || isSim()) {
            TalonFX motor = new TalonFX(RobotMap.ClimbMap.kMotorPort);
            NeutralModeUtils.setBrake(motor);

            if (isReal()) {
                motorIO = new MotorIOTalonFX(motor);
                limitSwitchIO = new SwitchIODigital(RobotMap.ClimbMap.kSwitchPort);
            } else {
                MotorIOTalonFXSim simMotor = new MotorIOTalonFXSim(motor,
                        new SingleJointedArmSimulation(DCMotor.getFalcon500(1), ClimberSimulationConstants.kGearRatio,
                                ClimberSimulationConstants.kInertia, ClimberSimulationConstants.kMinimumAngleRadians,
                                ClimberSimulationConstants.kMaximumAngleRadians,
                                ClimberSimulationConstants.kMinimumAngleRadians),
                        ClimberSimulationConstants.kGearRatio, ChassisReference.CounterClockwise_Positive);
                motorIO = simMotor;
                // The limit switch is pressed whenever the climber is (nearly) fully closed.
                limitSwitchIO = new SwitchIOSim(() -> simMotor
                        .getRotorPositionRotations() <= ClimberSimulationConstants.kHomeToleranceRotations);
            }
        }
        return new Climber(motorIO, limitSwitchIO);
    }

    /* ----------------------------- Transporters ---------------------------- */

    public static StorageTransporter storageTransporter() {
        MotorIO motorIO = kNoMotor;
        if (isReal() || isSim()) {
            TalonFX motor = new TalonFX(RobotMap.StorageTransportConstants.kMotorPort);
            NeutralModeUtils.setBrake(motor);
            motorIO = isReal() ? new MotorIOTalonFX(motor) : rollerSim(motor);
        }
        return new StorageTransporter(motorIO);
    }

    /**
     * @param simulatedBallAtEntrance in the simulator, whether the fuel simulation has a ball in the neck
     */
    public static NeckTransporter neckTransporter(BooleanSupplier simulatedBallAtEntrance) {
        MotorIO motorIO = kNoMotor;
        SwitchIO ballSwitchIO = kNoSwitch;
        if (isReal() || isSim()) {
            SparkMax motor = new SparkMax(RobotMap.NeckTransportMap.kMotorPort, MotorType.kBrushless);
            NeutralModeUtils.setBrake(motor);
            if (isReal()) {
                motorIO = new MotorIOSparkMax(motor);
                ballSwitchIO = new SwitchIODigital(RobotMap.NeckTransportMap.kEntryPhotoSwitchPort);
            } else {
                motorIO = new MotorIOSparkMaxSim(motor, DCMotor.getNEO(1),
                        new SimpleMotorSimulation(DCMotor.getNEO(1), RollerSimulationConstants.kGearRatio,
                                RollerSimulationConstants.kInertia),
                        RollerSimulationConstants.kGearRatio);
                ballSwitchIO = new SwitchIOSim(simulatedBallAtEntrance);
            }
        }
        return new NeckTransporter(motorIO, ballSwitchIO);
    }

    /** A free-spinning roller driven by a TalonFX, for the simulator. */
    private static MotorIOTalonFXSim rollerSim(TalonFX motor) {
        return new MotorIOTalonFXSim(motor,
                new SimpleMotorSimulation(DCMotor.getFalcon500(1), RollerSimulationConstants.kGearRatio,
                        RollerSimulationConstants.kInertia),
                RollerSimulationConstants.kGearRatio, ChassisReference.CounterClockwise_Positive);
    }

    /* ------------------------------- Swerve ------------------------------- */

    public static Swerve swerve() {
        if (!isReal() && !isSim()) {
            ModuleIO[] emptyModules = { new ModuleIO() {
            }, new ModuleIO() {
            }, new ModuleIO() {
            }, new ModuleIO() {
            } };
            return new Swerve(new GyroIO() {
            }, emptyModules, null);
        }

        GyroIOPigeon2 gyroIO = new GyroIOPigeon2();
        ModuleIOTalonFX[] moduleIOs = {
                new ModuleIOTalonFX(RobotMap.SwerveMap.FrontLeftModule.kConstants),
                new ModuleIOTalonFX(RobotMap.SwerveMap.FrontRightModule.kConstants),
                new ModuleIOTalonFX(RobotMap.SwerveMap.BackLeftModule.kConstants),
                new ModuleIOTalonFX(RobotMap.SwerveMap.BackRightModule.kConstants)
        };
        if (isReal()) {
            return new Swerve(gyroIO, moduleIOs, null);
        }

        // The simulation compares its true pose with the robot's own estimate, which only exists
        // once the Swerve subsystem has been built.
        Swerve[] swerve = new Swerve[1];
        SwerveSimulation simulation = new SwerveSimulation(moduleIOs, gyroIO,
                () -> swerve[0] != null ? swerve[0].getPose() : new Pose2d());
        swerve[0] = new Swerve(gyroIO, moduleIOs, simulation);
        return swerve[0];
    }

}
