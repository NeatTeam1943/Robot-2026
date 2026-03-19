package frc.robot;

import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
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
import frc.robot.Commands.IntakeCommands.IntakeCommand;
import frc.robot.Commands.IntakeCommands.IntakeRotation;
import frc.robot.Commands.ShooterCommands.SpinShooter;
import frc.robot.Commands.SwerveCommands.TeleopDrive;
import frc.robot.Commands.Transport.NeckEndToShooter;
import frc.robot.Commands.Transport.TransportStorage;
import frc.robot.Commands.Transport.TransportToNeckEnd;
import frc.robot.Commands.TurretCommands.Rotate;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.FieldConstans;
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
import frc.robot.Utils.Math.Field.FieldMath;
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

		mShooter.setDefaultCommand(SpinShooter
				.designatedVelocityToHubCommand(mShooter, new SpeedByTagSupplier(mSwerve::getPose))
				.unless(() -> !ShooterUtils.isInValidShootingArea(DriverStation.getAlliance().get(), mSwerve.getPose())
						|| mSwerve.getRobotRelativeSpeeds().vxMetersPerSecond != 0
						|| mSwerve.getRobotRelativeSpeeds().vyMetersPerSecond != 0));
		mTurret.setDefaultCommand(Rotate.rotate(mTurret,
				DriverStation.getAlliance().get() == DriverStation.Alliance.Blue ? FieldConstans.kHubMiddle
						: FieldMath.mirror(FieldConstans.kHubMiddle, true, false),
				() -> mSwerve.getPose().getTranslation(), () -> mSwerve.getGyroYaw().getDegrees()));

	}

	public Command getAutonomousCommand() {
		return mAutoChooser.getSelected();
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
				Commands.runOnce(() -> mTurret.rotateTurret(0), mTurret),
				Commands.runOnce(() -> mClimber.resetClimberPosition(), mClimber),
				Commands.runOnce(() -> mStorageTransporter.transportStorage(0), mStorageTransporter),
				Commands.runOnce(() -> mNeckTransport.transport(0), mNeckTransport));
	}

	public Command feedShooter() {
		return Commands.parallel(new TransportStorage(mStorageTransporter), new TransportToNeckEnd(mNeckTransport),
				new NeckEndToShooter(mNeckTransport, 0).unless(() -> SmartDashboard
						.getBoolean(DashboardConstants.TurretConstants.kIsAtTargetAngleKey, false) == false
						|| SmartDashboard.getBoolean(DashboardConstants.ShooterConstants.kIsAtTargetAngleKey,
								false) == false));
	}

	public Command openIntake() {
		return IntakeRotation.rotateIntakeToPosition(mIntakeAxis, IntakeConstants.IntakeAxisConstants.kExtendedAngle);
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

		mMechController.a().onTrue(
				new NeckEndToShooter(mNeckTransport, NeckTransportConstants.kNumberOfBallsToShoot)
						.alongWith(new TransportStorage(mStorageTransporter)));

		mMechController.x().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed));

		mMechController.b().whileTrue(new TransportToNeckEnd(mNeckTransport));

		mMechController.povUp()
				.whileTrue(new StartEndCommand(() -> mClimber.climb(-0.5), () -> mClimber.climb(0), mClimber));
		mMechController.povDown()
				.whileTrue(new StartEndCommand(() -> mClimber.climb(0.5), () -> mClimber.climb(0), mClimber));

		mMechController.povRight()
				.whileTrue(IntakeRotation.rotateIntakeToPosition(mIntakeAxis, IntakeAxisConstants.kExtendedAngle));

		// Mechanism bindings:
		// Left bumper: run the designated (tag-based) velocity-to-hub command while
		// held

		mMechController.y().whileTrue(
				SpinShooter.designatedVelocityToHubCommand(mShooter, mSpeedByTagSupplier));
		mMechController.x().whileTrue(new RunCommand(() -> mTurret.setEncoderValue(0), mTurret));

		mMechController.leftBumper()
				.whileTrue(Rotate.rotate(mTurret, FieldConstans.kHubMiddle,
						() -> (LimelightHelpers.getBotPoseEstimate_wpiBlue(RobotMap.VisionMap.klimelightName) == null
								? new Translation2d()
								: LimelightHelpers.getBotPoseEstimate_wpiBlue(RobotMap.VisionMap.klimelightName).pose
										.getTranslation()),
						() -> 0));

		mMechController.rightBumper()
				.onTrue(Rotate.rotate(() -> Math
						.abs(mMechController.getLeftX()) > TurretConstants.SlotConfigsConstants.Slot0configsConstants.kS
								? mMechController.getLeftX()
								: 0,
						mTurret));

	}
}
