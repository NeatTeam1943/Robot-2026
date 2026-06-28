
package frc.robot;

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
import frc.robot.Commands.ShooterCommands.SequentialShooter;
import frc.robot.Commands.ShooterCommands.SpinShooter;
import frc.robot.Commands.SwerveCommands.TeleopDrive;
import frc.robot.Commands.Transport.NeckEndToEndShooter;
import frc.robot.Commands.Transport.NeckEndToStartShooter;
import frc.robot.Commands.Transport.ReverseNeckTransport;
import frc.robot.Commands.Transport.ReverseTransportStorage;
import frc.robot.Commands.Transport.TransportStorage;
import frc.robot.Commands.Transport.TransportToNeckEnd;
import frc.robot.Commands.TurretCommands.Rotate;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.NeckTransportConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.Constants.IntakeConstants.IntakeAxisConstants;
import frc.robot.Subsystems.Climber;
import frc.robot.Subsystems.NeckTransporter;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.StorageTransporter;
import frc.robot.Subsystems.Turret;
import frc.robot.Subsystems.Swerve.AutoBuilderWrapper;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Subsystems.intake.Intake;
import frc.robot.Subsystems.Turret;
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
	private final Turret mTurret;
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
				SpinShooter.dutyCycleOutspeedSupllierRotation(mShooter, () -> mMechController.getRightY())
						.unless(() -> !SmartDashboard
								.getBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup, false)));

		mIntakeAxis.setDefaultCommand(IntakeRotation.rotateIntake(mIntakeAxis, () -> mMechController.getLeftY())
				.unless(() -> !SmartDashboard.getBoolean(DashboardConstants.BackupKeybindConstants.kIntakeAxisBackup,
						false)));

		mIntakeAxis.setDefaultCommand(Commands
				.run(() -> mIntakeAxis.moveIntake(IntakeAxisConstants.IntakeAxisSpeeds.kIntakeStallSpeed),
						mIntakeAxis));
	}

	public Command getAutonomousCommand() {
		return mAutoChooser.getSelected();
	}

	public Turret getTurret() {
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
		mTurret = new Turret();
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
		SmartDashboard.putBoolean(DashboardConstants.BackupKeybindConstants.kShooterBackup, false);
		AutoBuilderWrapper.ConfigureAutoBuilder(mSwerve);
		setNamedCommands();
		configureAutoChooser();
		configureDefaultCommands();
		configureButtonBindings();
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

		mDriverController.a().onTrue(Commands.runOnce(() -> mSwerve.zeroHeading()));

		/* Mechanic Controller Buttons */
		mMechController.rightTrigger().whileTrue(
				Commands.parallel(SpinShooter.designetedVelocityToHubCommand(mShooter, mSpeedByTagSupplier),
						Commands.sequence(Commands.waitUntil(() -> (mShooter
								.getCurrentRps() > ShooterUtils.calculateTargetRPS(mSpeedByTagSupplier) - 10)),
								Commands.parallel(new TransportStorage(mStorageTransporter),
										new NeckEndToEndShooter(mNeckTransport)))));
		// mMechController.rightTrigger().whileTrue(
		// new TransportStorage(mStorageTransporter)
		// .alongWith(new NeckEndToEndShooter(mNeckTransport))
		// .alongWith(SpinShooter.designetedVelocityToHubCommand(mShooter,
		// mSpeedByTagSupplier)));

		mMechController.b().whileTrue(Commands.parallel(
				new TransportStorage(mStorageTransporter),
				new NeckEndToEndShooter(mNeckTransport),
				SpinShooter.designetedVelocityToHubCommand(mShooter, mSpeedByTagSupplier)
		// Commands.repeatingSequence(IntakeToggle.openCloseSelection(mIntakeAxis))
		));

		mMechController.y().whileTrue(new TransportStorage(mStorageTransporter));

		mMechController.a().onTrue(IntakeToggle.openCloseSelection(mIntakeAxis));

		mMechController.back().whileTrue(new ReverseNeckTransport(mNeckTransport));

		mMechController.povDown().onTrue(new ExtendIntakeAxisCommand(mIntakeAxis,
				IntakeConstants.IntakeAxisConstants.IntakeAxisSpeeds.kIntakeExtensionSpeed));

		mMechController.povUp().onTrue(new FoldIntakeAxisCommand(mIntakeAxis));

		mMechController.leftTrigger().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed)
						.alongWith(new TransportStorage(mStorageTransporter)));

		mMechController.leftBumper().whileTrue(
				new IntakeCommand(mIntake, () -> -IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed)
						.alongWith(new ReverseTransportStorage(mStorageTransporter)));

	}
}