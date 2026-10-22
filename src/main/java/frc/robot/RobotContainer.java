
package frc.robot;

import frc.robot.Constants.DashboardConstants.SimulationKeyConstants;
import frc.robot.Constants.RobotMode;

import frc.robot.Utils.Simulation.FieldObstacles;
import frc.robot.Utils.Simulation.FuelSimulation;
import frc.robot.Utils.Simulation.FuelSimulation.Collider;
import frc.robot.Utils.Simulation.FuelSimulation.IntakeState;
import frc.robot.Utils.Simulation.FuelSimulation.ShooterState;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SimulationConstants.FuelSimulationConstants;
import frc.robot.Constants.SimulationConstants.TurretSimulationConstants;
import frc.lib.sim.SimulationManager;
import frc.lib.sim.SubmodelPose;
import java.util.ArrayList;
import java.util.List;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.MathUtil;

import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.RobotMap.ControllerMap;
import frc.robot.RobotMap.IntakeMap.intake;
import frc.robot.RobotMap.ClimbMap;
import frc.robot.Commands.ClimbCommands.Climb;
import frc.robot.Commands.IntakeCommands.ExtendIntakeAxisCommand;
import frc.robot.Commands.IntakeCommands.FoldIntakeAxisCommand;
import frc.robot.Commands.IntakeCommands.FoldIntakeToPositionWithOutTake;
import frc.robot.Commands.IntakeCommands.IntakeCommand;
import frc.robot.Commands.IntakeCommands.IntakeRotation;
import frc.robot.Commands.IntakeCommands.IntakeToggle;
import frc.robot.Commands.IntakeCommands.RotateIntakeToPositionWithOutTake;
import frc.robot.Commands.ShooterCommands.SpinShooter;
import frc.robot.Commands.SwerveCommands.TeleopDrive;
import frc.robot.Commands.Transport.NeckEndToEndShooter;
import frc.robot.Commands.Transport.NeckEndToStartShooter;
import frc.robot.Commands.Transport.ReverseNeckTransport;
import frc.robot.Commands.Transport.ReverseTransportStorage;
import frc.robot.Commands.Transport.TransportStorage;
import frc.robot.Commands.Transport.TransportToNeckEnd;
import frc.robot.Commands.TurretCommands.AutoAimCommand;
import frc.robot.Commands.TurretCommands.Rotate;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.NeckTransportConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.StaticTurretConstants;
import frc.robot.Constants.IntakeConstants.IntakeAxisConstants;
import frc.robot.Subsystems.Climber;
import frc.robot.Subsystems.NeckTransporter;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.StorageTransporter;
import frc.robot.Subsystems.StaticTurret;
import frc.robot.Subsystems.Swerve.AutoBuilderWrapper;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Subsystems.intake.Intake;
import frc.robot.Subsystems.StaticTurret;
import frc.robot.Subsystems.Climber;
import frc.robot.Subsystems.StorageTransporter;
import frc.robot.Subsystems.NeckTransporter;
import frc.robot.Utils.LimelightHelpers;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;
import frc.robot.Utils.SpeedCalculators.SpeedByDashboardSupplier;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;
import edu.wpi.first.wpilibj2.command.button.Trigger;

@SuppressWarnings("unused")

public class RobotContainer {

	/* Simulation (only created when running on the desktop simulator) */
	private SimulationManager mSimulationManager;
	private FuelSimulation mFuelSimulation;

	/**
	 * Called from Robot.simulationPeriodic, after every subsystem has run its own
	 * simulation.
	 */
	public void updateSimulation() {
		if (mSimulationManager != null) {
			mSimulationManager.update();
			displaySimulationControls();
		}
	}

	/**
	 * True in the simulator when one gamepad both drives and runs the mechanisms.
	 */
	private static boolean isSingleController() {
		return RobotMode.kCurrentMode == RobotMode.Mode.SIM
				&& frc.robot.Constants.SimulationConstants.kSingleController;
	}

	private CommandXboxController mDriverController;
	private CommandXboxController mMechController;

	/* Subsystems */
	private final Swerve mSwerve;
	// public final SysidSwerve mSwerve; //use this for sysid testing
	private final StaticTurret mTurret;
	private final Shooter mShooter;
	private final Intake mIntake;
	public final IntakeAxis mIntakeAxis;
	private final Climber mClimber;
	private final StorageTransporter mStorageTransporter;
	private final NeckTransporter mNeckTransport;
	private final SpeedByTagSupplier mSpeedByTagSupplier;

	/* Path Planner */
	private SendableChooser<Command> mAutoChooser;

	private void configureDefaultCommands() {
		mSwerve.setDefaultCommand(
				new TeleopDrive(
						mSwerve,
						() -> mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kStrafeAxis),
						() -> mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kTranslationAxis),
						() -> -mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kRotationAxis),
						() -> mDriverController.leftBumper().getAsBoolean()));

		// mShooter.setDefaultCommand(Commands.either(
		// SpinShooter.dutyCycleOutSpeedSupplierRotation(mShooter,
		// () -> mMechController.getLeftY() > ControllerConstants.kMinSubsystemSpeed
		// ? mMechController.getLeftY()
		// : ControllerConstants.kDeadbandReset),
		// SpinShooter.velocityVoltageSpeedSupplierCommand(mShooter,
		// new
		// SpeedByDashboardSupplier(DashboardConstants.ShooterConstants.kSetShooterRpsKey)),
		// () -> mMechController.getLeftY() > ShooterConstants.Tolerance.kFeedForward));
		// The turret turns with the mech controller's left stick X (the triggers run
		// the intake).
		mTurret.setDefaultCommand(Rotate.rotate(
				() -> {
					// With one controller the left stick drives, so the turret uses the right stick
					// Y.
					// TEMP: in the sim the turret is on joystick 0 (driver) right stick Y for
					// testing.
					double axis = (isSingleController() || RobotMode.kCurrentMode == RobotMode.Mode.SIM)
							? -mDriverController.getRightY()
							: mMechController.getLeftX();
					return Math.abs(axis) > ControllerConstants.kDeadbandReset ? axis : 0;
				},
				mTurret));

		mShooter.setDefaultCommand(
				SpinShooter
						.dutyCycleOutspeedSupllierRotation(mShooter,
								() -> Math.abs(mMechController.getLeftY()) > ControllerConstants.kDeadbandReset
										? -mMechController.getLeftY()
										: 0)
						.unless(() -> !SmartDashboard
								.getBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup, false)));

		mIntakeAxis.setDefaultCommand(Commands
				.run(() -> mIntakeAxis.moveIntake(IntakeAxisConstants.IntakeAxisSpeeds.kIntakeStallSpeed),
						mIntakeAxis));
		// mClimber.setDefaultCommand(Commands.run(
		// () -> mClimber

		// .climb(Math.abs(mMechController.getLeftY()) > 0.1 ?
		// (-mMechController.getLeftY()) : 0),
		// mClimber));
	}

	public Command getAutonomousCommand() {
		return mAutoChooser.getSelected();
	}

	public StaticTurret getTurret() {
		return mTurret;
	}

	/**
	 * Creates a command that resets all subsystems in parallel.
	 */
	public Command resetAll() {
		return Commands.parallel(
				Commands.runOnce(() -> {
					mSwerve.stopSwerve();
					mSwerve.zeroHeading();
					mSwerve.resetModulesToAbsolute();
					mSwerve.setPose(new Pose2d());
				}, mSwerve),
				Commands.runOnce(() -> mShooter.shoot(0), mShooter),
				Commands.runOnce(() -> mIntake.intake(0), mIntake),
				Commands.runOnce(() -> mIntakeAxis.stopAxis(), mIntakeAxis),
				Rotate.zeroTurret(mTurret).withTimeout(3),
				Commands.runOnce(() -> mClimber.resetClimberPosition(), mClimber),
				Commands.runOnce(() -> mStorageTransporter.transportStorage(0), mStorageTransporter),
				Commands.runOnce(() -> mNeckTransport.transport(0), mNeckTransport))
				.withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
	}

	public RobotContainer() {

		mDriverController = new CommandXboxController(RobotMap.ControllerMap.DriveController.kDriverControllerPort);
		mMechController = isSingleController() ? mDriverController
				: new CommandXboxController(RobotMap.ControllerMap.MechanismController.kMechanisemControllerPort);

		/* Subsystems */
		mSwerve = RobotIO.swerve();
		mTurret = RobotIO.turret();
		// mSwerve = new SysidSwerve(); // Use this for sysid testing
		// comment the first one when testing Sysid Since it won't work otherwise it
		// will declare 2 motors on same port

		mShooter = RobotIO.shooter();
		mIntake = RobotIO.intake();
		mIntakeAxis = RobotIO.intakeAxis();
		mClimber = RobotIO.climber();
		mStorageTransporter = RobotIO.storageTransporter();
		mNeckTransport = RobotIO.neckTransporter(
				() -> mFuelSimulation != null && mFuelSimulation.isBallInNeck());
		mSpeedByTagSupplier = new SpeedByTagSupplier(mSwerve::getPose);
		SmartDashboard.putBoolean(DashboardConstants.BackupKeybindConstants.kIntakeAxisBackup, false);
		SmartDashboard.putBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup, false);
		AutoBuilderWrapper.ConfigureAutoBuilder(mSwerve);
		setNamedCommands();
		configureAutoChooser();
		configureDefaultCommands();
		configureButtonBindings();
		if (RobotMode.kCurrentMode == RobotMode.Mode.SIM) {
			mFuelSimulation = new FuelSimulation(mSwerve::getSimulationChassis,
					() -> {
						Translation3d roller = mIntakeAxis.getSimulationRollerPosition();
						// The roller reaches the fuel while it is low, as drawn.
						return new IntakeState(roller.getZ() < FuelSimulationConstants.kIntakePickupHeightMeters,
								mIntake.isRunning(), roller);
					},
					() -> new ShooterState(mShooter.getCurrentRps(), mTurret.getSimulationShotHeadingRadians(),
							mTurret.getSimulationShotStart(), mNeckTransport.isSimulationFeedingShooter(),
							mStorageTransporter.isSimulationFeedingNeck()),
					() -> getSimulationColliders(),
					FieldObstacles.createField());
			// Draw the balls inside the robot at the same pose as the 3D robot.
			mFuelSimulation.setDisplayPoseSupplier(mSwerve::getDisplayPose3d);
			// Each ball that leaves the shooter takes some of the flywheel's speed with it.
			mFuelSimulation.setShotListener(mShooter::applySimulationBallDrag);
			// Register every subsystem here. The component poses must be in model_N.glb order.
			mSimulationManager = new SimulationManager()
					.withMinimumBatteryVoltage(SimulationConstants.kMinimumBatteryVoltage)
					.addCurrentDraw(mSwerve::getSupplyCurrentAmps)
					.addCurrentDraw(mShooter::getSupplyCurrentAmps)
					.addCurrentDraw(mTurret::getSupplyCurrentAmps)
					.addCurrentDraw(mIntakeAxis::getSupplyCurrentAmps)
					.addCurrentDraw(mClimber::getSupplyCurrentAmps)
					.addCurrentDraw(mIntake::getSupplyCurrentAmps)
					.addCurrentDraw(mStorageTransporter::getSupplyCurrentAmps)
					.addCurrentDraw(mNeckTransport::getSupplyCurrentAmps)
					.addComponentPose(mClimber::getSimulationComponentPose) // model_0.glb
					.addComponentPose(mTurret::getSimulationComponentPose) // model_1.glb
					.addComponentPose(mIntakeAxis::getSimulationComponentPose) // model_2.glb
					.addComponentPose(() -> mIntake.getSimulationRollerPose(mIntakeAxis.getSimulationAngleRadians(),
							mIntakeAxis.getSimulationPivot())) // model_3.glb
					.addUpdatable(mFuelSimulation::update);
			SubmodelPose.setRobotPoseSupplier(mSwerve::getPose);
			configureSimulationControls();
		}
	}

	/**
	 * Simulator only: reloads the robot's starting balls. Called each time the
	 * robot is enabled.
	 */
	public void reloadSimulationFuel() {
		if (mFuelSimulation != null) {
			mFuelSimulation.reloadRobot();
		}
	}

	/**
	 * The moving parts fuel bounces off: the turret, and the intake arm while it is
	 * out.
	 */
	private List<Collider> getSimulationColliders() {
		List<Collider> colliders = new ArrayList<>();
		colliders.add(mTurret.getSimulationCollider());
		Collider intakeArm = mIntakeAxis.getSimulationCollider();
		if (intakeArm != null) {
			colliders.add(intakeArm);
		}
		return colliders;
	}

	/* Chooses an auto for Path Planner */
	private void configureAutoChooser() {
		mAutoChooser = AutoBuilderWrapper.getAutoChooser();

		SmartDashboard.putData(DashboardConstants.kAutoChooserKey, mAutoChooser);
		/* Game Autos */

		mAutoChooser.addOption(AutoConstants.AutoNameKeyConstants.kMoveForwardKey,
				new PathPlannerAuto(AutoConstants.AutoNameConstants.kMoveForwardName));
	}

	private void setNamedCommands() {
	}

	public void configureButtonBindings() {

		/* Driver Controller Buttons */

		if (!isSingleController()) {
			mDriverController.a().onTrue(Commands.runOnce(() -> mSwerve.zeroHeading()));

			// mDriverController.b().whileTrue(
			// AutoAimCommand.autoAim(mSwerve, () -> mSwerve.getPose().getTranslation(),
			// mDriverController));
		}
		/* Mechanic Controller Buttons */

		SmartDashboard.putNumber("RPS", 0);
		mDriverController.x().whileTrue(Commands.parallel(
				new TransportStorage(mStorageTransporter),
				new NeckEndToEndShooter(mNeckTransport),
				Commands.runOnce(() -> SmartDashboard.putNumber("KrpsTurret",
						ShooterConstants.RpsClass
								.kRpsFormula(
										SmartDashboard.getNumber(DashboardConstants.SwerveKeyConstants.kDistanceFromHub,
												0)))),
				Commands.either(
						Commands.run(() -> mShooter.setVelocityRps(SmartDashboard.getNumber("RPS",
								0)), mShooter),
						SpinShooter
								.dutyCycleOutspeedSupllierRotation(mShooter,
										() -> Math.abs(mMechController.getRightY()) > ControllerConstants.kDeadbandReset
												? -mMechController.getRightY()
												: 0),
						() -> !SmartDashboard
								.getBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup,
										false))));

		// mDriverController.x().whileTrue(Commands.parallel(
		// new TransportStorage(mStorageTransporter),
		// new NeckEndToEndShooter(mNeckTransport),
		// SpinShooter.dutyCycleOutspeedSupllierRotation(mShooter,
		// () -> 1)));

		mDriverController.y().whileTrue(
				new TransportStorage(mStorageTransporter).alongWith(new NeckEndToEndShooter(mNeckTransport)));

		mDriverController.b().onTrue(IntakeToggle.openCloseSelection(mIntakeAxis));

		mDriverController.povDown()
				.onTrue(new ExtendIntakeAxisCommand(mIntakeAxis,
						IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeExtensionSpeed));
		mDriverController.povUp().onTrue(new FoldIntakeAxisCommand(mIntakeAxis));

		mDriverController.povRight()
				.onTrue(Commands.run(() -> mClimber.climb(ClimberConstants.kClimbSpeed), mClimber)
						.until(() -> mClimber.getClimberLimitSwitch()));

		mDriverController.povLeft()
				.onTrue(new Climb(mClimber, ClimberConstants.kOpenedRotations));

		mDriverController.leftTrigger().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed)
						.alongWith(new TransportStorage(mStorageTransporter)));

		mDriverController.leftBumper().whileTrue(
				new IntakeCommand(mIntake, () -> -IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed)
						.alongWith(new ReverseTransportStorage(mStorageTransporter)));

		// mDriverController.x().whileTrue(new ReverseNeckTransport(mNeckTransport));

		mDriverController.start().onTrue(Rotate.zeroTurret(mTurret));

		if (RobotMode.kCurrentMode == RobotMode.Mode.SIM) {
			// The Sim GUI's mapped gamepad does not pass the d-pad through (the logs show
			// zero POVs),
			// so these buttons repeat the d-pad actions in the simulator only.
			mDriverController.back().onTrue(new ExtendIntakeAxisCommand(mIntakeAxis,
					IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeExtensionSpeed)); // d-pad down
			mDriverController.rightBumper().onTrue(new FoldIntakeAxisCommand(mIntakeAxis)); // d-pad up
			mDriverController.rightStick()
					.onTrue(Commands.run(() -> mClimber.climb(ClimberConstants.kClimbSpeed), mClimber)
							.until(() -> mClimber.getClimberLimitSwitch())); // d-pad right
			mDriverController.leftStick()
					.onTrue(new Climb(mClimber, ClimberConstants.kOpenedRotations)); // d-pad left
		}
	}

	/**
	 * Enable the test from the simulator's NetworkTables GUI or another dashboard.
	 */
	private void configureSimulationControls() {
		SmartDashboard.putBoolean(SimulationKeyConstants.kDriveTestEnabledKey, false);
		SmartDashboard.putNumber(SimulationKeyConstants.kTestVxMetersPerSecondKey, 1.0);
		SmartDashboard.putNumber(SimulationKeyConstants.kTestVyMetersPerSecondKey, 0.0);
		SmartDashboard.putNumber(SimulationKeyConstants.kTestOmegaRadiansPerSecondKey, 0.0);
		new Trigger(() -> SmartDashboard.getBoolean(SimulationKeyConstants.kDriveTestEnabledKey, false))
				.whileTrue(Commands.runEnd(() -> mSwerve.runPureVelocity(
						new ChassisSpeeds(
								MathUtil.clamp(SmartDashboard.getNumber(
										SimulationKeyConstants.kTestVxMetersPerSecondKey, 0), -4.5, 4.5),
								MathUtil.clamp(SmartDashboard.getNumber(
										SimulationKeyConstants.kTestVyMetersPerSecondKey, 0), -4.5, 4.5),
								MathUtil.clamp(SmartDashboard.getNumber(
										SimulationKeyConstants.kTestOmegaRadiansPerSecondKey, 0), -6.283, 6.283))),
						mSwerve::stopSwerve, mSwerve));
		mAutoChooser.addOption("Simulation Drive Forward 2 Seconds",
				Commands.runEnd(() -> mSwerve.runPureVelocity(
						new ChassisSpeeds(1, 0, 0)),
						mSwerve::stopSwerve, mSwerve).withTimeout(2));
	}

	/**
	 * Trace controller input and enable state when diagnosing a stationary robot.
	 */
	private void displaySimulationControls() {
		SmartDashboard.putBoolean(SimulationKeyConstants.kRobotEnabledKey, DriverStation.isEnabled());
		SmartDashboard.putBoolean(SimulationKeyConstants.kTeleopEnabledKey, DriverStation.isTeleopEnabled());
		SmartDashboard.putBoolean(SimulationKeyConstants.kDriverControllerConnectedKey,
				mDriverController.getHID().isConnected());
		SmartDashboard.putNumber(SimulationKeyConstants.kDriverLeftXKey, mDriverController.getLeftX());
		SmartDashboard.putNumber(SimulationKeyConstants.kDriverLeftYKey, mDriverController.getLeftY());
		SmartDashboard.putNumber(SimulationKeyConstants.kDriverRightXKey, mDriverController.getRightX());
		// The mechanism controller is on its own port (Joystick 1 in the Sim GUI, the
		// second slot).
		SmartDashboard.putBoolean(SimulationKeyConstants.kMechControllerConnectedKey,
				mMechController.getHID().isConnected());
		SmartDashboard.putNumber(SimulationKeyConstants.kMechLeftXKey, mMechController.getLeftX());
		SmartDashboard.putNumber(SimulationKeyConstants.kMechLeftYKey, mMechController.getLeftY());
	}
}