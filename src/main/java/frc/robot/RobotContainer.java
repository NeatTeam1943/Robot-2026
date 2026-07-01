
package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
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
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;
import frc.robot.Utils.SpeedCalculators.SpeedByDashboardSupplier;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;
import edu.wpi.first.wpilibj2.command.button.Trigger;

@SuppressWarnings("unused")

public class RobotContainer {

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
	private SendableChooser<String> mAutoChooser;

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
		// mTurret.setDefaultCommand(Rotate
		// .rotate(() -> (mMechController.getRightTriggerAxis() -
		// mMechController.getLeftTriggerAxis()), mTurret));
		// mShooter.setDefaultCommand(SpinShooter.designetedVelocityToHubCommand(mShooter,
		// mSpeedByTagSupplier)
		// .until(() -> (mShooter.getCurrentRps() >
		// ShooterUtils.calculateTargetRPS(mSpeedByTagSupplier)))
		// .andThen(Commands.parallel(
		// new TransportStorage(mStorageTransporter),
		// new NeckEndToEndShooter(mNeckTransport),
		// SpinShooter.designetedVelocityToHubCommand(mShooter,
		// mSpeedByTagSupplier)))
		// .unless(mMechController.rightTrigger()));

		mShooter.setDefaultCommand(
				SpinShooter
						.dutyCycleOutspeedSupllierRotation(mShooter,
								() -> Math.abs(mMechController.getLeftY()) > ControllerConstants.kDeadbandReset
										? -mMechController.getLeftY()
										: 0)
						.unless(() -> !SmartDashboard
								.getBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup, false)));

		mIntakeAxis.setDefaultCommand(IntakeRotation.rotateIntake(mIntakeAxis, () -> mMechController.getLeftY())
				.unless(() -> !SmartDashboard.getBoolean(DashboardConstants.BackupKeybindConstants.kIntakeAxisBackup,
						false)));

		mIntakeAxis.setDefaultCommand(Commands
				.run(() -> mIntakeAxis.moveIntake(IntakeAxisConstants.IntakeAxisSpeeds.kIntakeStallSpeed),
						mIntakeAxis));

		mClimber.setDefaultCommand(new RunCommand(() -> mClimber.climb(Math.abs(mMechController.getRightY()) >= 0.1 ? 0 : mMechController.getRightY()), mClimber)
				.unless(() -> !SmartDashboard.getBoolean(DashboardConstants.BackupKeybindConstants.kClimberBackup,
						false)));
		// mClimber.setDefaultCommand(Commands.run(
		// () -> mClimber

		// .climb(Math.abs(mMechController.getLeftY()) > 0.1 ?
		// (mMechController.getLeftY()) : 0),
		// mClimber));
	}

	public Command getAutonomousCommand() {
		return AutoBuilder.buildAuto(mAutoChooser.getSelected());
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
				Rotate.zeroTurret(mTurret),
				Commands.runOnce(() -> mIntakeAxis.stopAxis(), mIntakeAxis),
				Commands.runOnce(() -> mClimber.resetClimberPosition(), mClimber),
				Commands.runOnce(() -> mStorageTransporter.transportStorage(0), mStorageTransporter),
				Commands.runOnce(() -> mNeckTransport.transport(0), mNeckTransport));
	}

	public RobotContainer() {

		mDriverController = new CommandXboxController(RobotMap.ControllerMap.DriveController.kDriverControllerPort);
		mMechController = new CommandXboxController(
				RobotMap.ControllerMap.MechanismController.kMechanisemControllerPort);

		/* Subsystems */
		mSwerve = new Swerve();
		mTurret = new StaticTurret();
		// mSwerve = new SysidSwerve(); // Use this for sysid testing
		// comment the first one when testing Sysid Since it won't work otherwise it
		// will declare 2 motors on same port

		mShooter = new Shooter();
		mIntake = new Intake();
		mIntakeAxis = new IntakeAxis();
		mClimber = new Climber();
		mStorageTransporter = new StorageTransporter();
		mNeckTransport = new NeckTransporter();
		mSpeedByTagSupplier = new SpeedByTagSupplier(mSwerve::getPose);
		SmartDashboard.putBoolean(DashboardConstants.BackupKeybindConstants.kIntakeAxisBackup, false);
		SmartDashboard.putBoolean(DashboardConstants.BackupKeybindConstants.kClimberBackup, false);
		SmartDashboard.putBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup, false);
		AutoBuilderWrapper.ConfigureAutoBuilder(mSwerve);
		setNamedCommands();
		configureAutoChooser();
		configureDefaultCommands();
		configureButtonBindings();
	}

	public Swerve getSwerve() {
		return mSwerve;
	}

	/* Chooses an auto for Path Planner */
	private void configureAutoChooser() {
		mAutoChooser = new SendableChooser<>();

		SmartDashboard.putData(DashboardConstants.kAutoChooserKey, mAutoChooser);
		/* Game Autos */

		mAutoChooser.addOption(AutoConstants.AutoNameKeyConstants.kNoneKey,null);

		mAutoChooser.addOption(AutoConstants.AutoNameKeyConstants.kMoveForwardKey,
				AutoConstants.AutoNameConstants.kMoveForwardName);

		mAutoChooser.addOption(AutoConstants.AutoNameKeyConstants.kMoveForwardWithRotKey,
				AutoConstants.AutoNameConstants.kMoveForwardWithRotKey);
	}

	private void setNamedCommands() {
	}

	public void configureButtonBindings() {

		/* Driver Controller Buttons */

		mDriverController.a().onTrue(Commands.runOnce(() -> mSwerve.zeroHeading()));

		mDriverController.b().whileTrue(
				AutoAimCommand.autoAim(mSwerve, () -> mSwerve.getPose().getTranslation(), mDriverController));
		/* Mechanic Controller Buttons */

		SmartDashboard.putNumber("RPS", 0);
		mMechController.rightTrigger().whileTrue(Commands.parallel(
				new TransportStorage(mStorageTransporter),
				new NeckEndToEndShooter(mNeckTransport),
				// Commands.runOnce(() -> SmartDashboard.putNumber("KrpsTurret", ShooterConstants.RpsClass
				// 		.kRpsFormula(
				// 				SmartDashboard.getNumber(DashboardConstants.SwerveKeyConstants.kDistanceFromHub, 0)))),
				Commands.either(
						SpinShooter.designetedVelocityToHubCommand(mShooter, mSpeedByTagSupplier),
						SpinShooter
								.dutyCycleOutspeedSupllierRotation(mShooter,
										() -> Math.abs(mMechController.getRightY()) > ControllerConstants.kDeadbandReset
												? -mMechController.getRightY()
												: 0),
						() -> !SmartDashboard
								.getBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup, false))));

		mMechController.y().whileTrue(
				new TransportStorage(mStorageTransporter).alongWith(new NeckEndToEndShooter(mNeckTransport)));

		mMechController.b().onTrue(IntakeToggle.openCloseSelection(mIntakeAxis));

		mMechController.povDown().onTrue(new ExtendIntakeAxisCommand(mIntakeAxis,
				IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeExtensionSpeed));

		mMechController.povUp().onTrue(new FoldIntakeAxisCommand(mIntakeAxis));

		mMechController.povUp()
				.whileTrue(new Climb(mClimber, ClimberConstants.kOpenedRotations));
		mMechController.povDown()
				.whileTrue(new Climb(mClimber, ClimberConstants.kClosedRotations));

		mMechController.povRight().onTrue(new RotateIntakeToPositionWithOutTake(mIntakeAxis, mIntake,
				IntakeConstants.IntakeAxisConstants.kExtendedAngle));
		mMechController.povLeft().onTrue(new FoldIntakeToPositionWithOutTake(mIntakeAxis, mIntake));

		mMechController.leftTrigger().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed)
						.alongWith(new TransportStorage(mStorageTransporter)));

		mMechController.leftBumper().whileTrue(
				new IntakeCommand(mIntake, () -> -IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed)
						.alongWith(new ReverseTransportStorage(mStorageTransporter)));

		mMechController.x().whileTrue(new ReverseNeckTransport(mNeckTransport));

		mMechController.start().onTrue(Rotate.zeroTurret(mTurret));
	}
}
