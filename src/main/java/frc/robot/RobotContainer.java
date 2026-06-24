
package frc.robot;

import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Commands.ClimbCommands.Climb;
import frc.robot.Commands.IntakeCommands.ExtendIntakeAxisCommand;
import frc.robot.Commands.IntakeCommands.FoldIntakeAxisCommand;
import frc.robot.Commands.IntakeCommands.FoldIntakeToPositionWithOutTake;
import frc.robot.Commands.IntakeCommands.IntakeCommand;
import frc.robot.Commands.IntakeCommands.IntakeCommandByConstant;
import frc.robot.Commands.IntakeCommands.IntakeRotation;
import frc.robot.Commands.IntakeCommands.IntakeToggle;
import frc.robot.Commands.IntakeCommands.RotateIntakeToPositionWithOutTake;
import frc.robot.Commands.IntakeCommands.IntakeRotation;
import frc.robot.Commands.ShooterCommands.SpinShooter;
import frc.robot.Commands.SwerveCommands.LimelightSwerve;
import frc.robot.Commands.SwerveCommands.TeleopDrive;
import frc.robot.Commands.Transport.NeckEndToEndShooter;
import frc.robot.Commands.Transport.NeckEndToStartShooter;
import frc.robot.Commands.Transport.ReverseNeckTransport;
import frc.robot.Commands.Transport.ReverseTransportStorage;
import frc.robot.Commands.Transport.TransportStorage;
import frc.robot.Commands.Transport.TransportToNeckEnd;
import frc.robot.Commands.TurretCommands.Rotate;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.ShooterUtils.ShooterUtils;
import frc.robot.Utils.SpeedCalculators.SpeedByDashboardSupplier;
import frc.robot.Utils.SpeedCalculators.SpeedByTagSupplier;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.IntakeConstants.IntakeAxisConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Climber;
import frc.robot.Subsystems.NeckTransporter;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.StorageTransporter;
import frc.robot.Subsystems.Turret;
import frc.robot.Subsystems.Swerve.AutoBuilderWrapper;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.intake.Intake;
import frc.robot.Subsystems.intake.IntakeAxis;

@SuppressWarnings("unused")

/**
 * Cleaned RobotContainer: initializes controllers, subsystems, default
 * commands, button bindings and auto chooser.
 */
public class RobotContainer {

	private final CommandXboxController mDriverController;
	private final CommandXboxController mMechController;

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

		// mIntake.setDefaultCommand(Commands.run(
		// () -> mIntake.intake(mMechController.getLeftTriggerAxis() -
		// mMechController.getRightTriggerAxis()),
		// mIntake));

		// mStorageTransporter.setDefaultCommand(Commands.run(
		// () -> mStorageTransporter
		// .transportStorage(mMechController.getLeftTriggerAxis() -
		// mMechController.getRightTriggerAxis()),
		// mStorageTransporter));

		// mNeckTransport.setDefaultCommand(Commands.run(() -> mNeckTransport.transport(
		// mMechController.getLeftTriggerAxis() -
		// mMechController.getRightTriggerAxis()), mNeckTransport));

		mClimber.setDefaultCommand(Commands.run(
				() -> mClimber.climb(mMechController.getLeftTriggerAxis() - mMechController.getRightTriggerAxis()),
				mClimber));

		mTurret.setDefaultCommand(
				Rotate.rotate(mTurret, FieldConstants.getHubMiddle(), mSwerve::getTranslation,
						() -> mSwerve.getGyroYaw().getDegrees(), mDriverController));

		mIntakeAxis.setDefaultCommand(Commands
				.run(() -> mIntakeAxis.moveIntake(IntakeAxisConstants.IntakeAxisSpeeds.kIntakeStallSpeed), mIntakeAxis)
				.until(() -> !mIntakeAxis.isFolded()));

		mClimber.setDefaultCommand(Commands.run(() -> mClimber.climb(mMechController.getLeftY()), mClimber)
				.unless(() -> Math.abs(mMechController.getLeftY()) < 0.1));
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
				Commands.runOnce(() -> mShooter.stopFlywheel(), mShooter),
				Commands.runOnce(() -> mIntake.intake(0), mIntake),
				Commands.runOnce(() -> mIntakeAxis.stopAxis(), mIntakeAxis),
				Rotate.zeroTurret(mTurret),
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
		mSpeedByTagSupplier = new SpeedByTagSupplier(() -> mSwerve.getPose());
		mShooter = new Shooter();
		mIntake = new Intake();
		mIntakeAxis = new IntakeAxis();
		mClimber = new Climber();
		mStorageTransporter = new StorageTransporter();
		mNeckTransport = new NeckTransporter();
		AutoBuilderWrapper.ConfigureAutoBuilder(mSwerve);
		configureAutoChooser();
		configureDefaultCommands();
		configureAutoChooser();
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

	public void configureButtonBindings() {

		/* Driver Controller Buttons */

		mDriverController.a().onTrue(Commands.runOnce(() -> mSwerve.zeroHeading()));

		// mDriverController.b().whileTrue(LimelightSwerve.AlignInFrontOfTag(mSwerve));

		/* Mechanic Controller Buttons */

		mDriverController.b().whileTrue(
				new TransportStorage(mStorageTransporter)
						.alongWith(new NeckEndToEndShooter(mNeckTransport))
						.alongWith(SpinShooter.designetedVelocityToHubCommand(mShooter, mSpeedByTagSupplier)));
		mMechController.b().whileTrue(SpinShooter.designetedVelocityToHubCommand(mShooter, mSpeedByTagSupplier));
		mMechController.y().whileTrue(SpinShooter.dutyCycleOutspeedSupllierRotation(mShooter, () -> -1));

		mMechController.x().whileTrue(
				new TransportStorage(mStorageTransporter)
						.alongWith(new NeckEndToEndShooter(mNeckTransport)));

		/* Climb Manual Control */

		// mMechController.povUp()
		// .whileTrue(new StartEndCommand(() -> mClimber.climb(-0.5), () ->
		// mClimber.climb(0), mClimber));
		// mMechController.povDown()
		// .whileTrue(new StartEndCommand(() -> mClimber.climb(0.5), () ->
		// mClimber.climb(0), mClimber));

		/* Climb Automatic Control */

		mMechController.povUp()
				.whileTrue(new Climb(mClimber, ClimberConstants.kOpenedRotations));
		mMechController.povDown()
				.whileTrue(new Climb(mClimber, ClimberConstants.kClosedRotations));

		mMechController.povRight().onTrue(new RotateIntakeToPositionWithOutTake(mIntakeAxis, mIntake,
				IntakeConstants.IntakeAxisConstants.kExtendedAngle));
		mMechController.povLeft().onTrue(new FoldIntakeToPositionWithOutTake(mIntakeAxis, mIntake));

		mMechController.rightBumper().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed)
						.alongWith(new TransportStorage(mStorageTransporter)));

		mMechController.leftBumper().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed));

		mMechController.rightBumper().whileTrue(
				Commands.either(SpinShooter.velocityVoltageSpeedSupplierCommand(mShooter, () -> 5),
						SpinShooter.dutyCycleOutspeedSupllierRotation(mShooter, mMechController::getRightY),
						() -> {
							System.out.println("Using Velocity Voltage Control");
							return mMechController.getRightY() < ShooterConstants.Tolerance.kFeedForward;
						}));

		mMechController.x().whileTrue(new IntakeCommand(mIntake, () -> 0.4));

		mMechController.y()
				.whileTrue(new RunCommand(() -> mStorageTransporter.transportStorage(1), mStorageTransporter));

		mMechController.b().whileTrue(new TransportToNeckEnd(mNeckTransport));

		mMechController.rightTrigger().whileTrue(new TransportStorage(mStorageTransporter));

		mMechController.leftTrigger().whileTrue(new Climb(mClimber, ClimberConstants.kOpenedRotations)); // to constant
		mMechController.povDown().whileTrue(new Climb(mClimber, ClimberConstants.kClosedRotations));

		mMechController.start().whileTrue(Rotate.zeroTurret(mTurret));

		mMechController.b().whileTrue(IntakeRotation.foldIntakeAxis(mIntakeAxis));

		// mMechController.povUp().whileTrue(
		// IntakeRotation.rotateIntakeToPosition(mIntakeAxis,
		// IntakeConstants.IntakeAxisConstants.kExtendedAngle));
		// mMechController.povDown().whileTrue(
		// IntakeRotation.rotateIntakeToPosition(mIntakeAxis, 0)); // no constans

		mMechController.povLeft().whileTrue(new RunCommand(() -> {
			mIntakeAxis.foldIntake(-0.05);
		}, mIntakeAxis));

		mMechController.povRight().whileTrue(new RunCommand(() -> {
			mIntakeAxis.foldIntake(0.05);
		}, mIntakeAxis));

		// mMechController.start().whileTrue(SpinShooter.VelocityVoltageSpeedSupplierCommand(mShooter,
		// new
		// SpeedByDashboardSupplier(DashboardConstants.ShooterConstants.kSetShooterRps
		// ))); //difrent binding

		// Mechanism bindings:
		// Left bumper: run the designated (tag-based) velocity-to-hub command while
		// held

		mMechController.leftBumper().whileTrue(
				SpinShooter.designetedVelocityToHubCommand(mShooter, new SpeedByTagSupplier(mSwerve::getPose)));

		// Right bumper: while held, run velocity/voltage supplier using left stick Y as
		// the control input
		mMechController.rightBumper().whileTrue(
				SpinShooter.velocityVoltageSpeedSupplierCommand(mShooter, () -> mMechController.getLeftY()));

		// Right trigger: while held, run a direct shoot using the right stick Y as the
		// duty input
		mMechController.rightTrigger()
				.whileTrue(Commands.run(() -> mShooter.shoot(mMechController.getRightY()), mShooter));

	}
}
