package frc.robot;

import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.RobotMap.ControllerMap;
import frc.robot.RobotMap.IntakeMap.intake;
import frc.robot.RobotMap.ClimbMap;
import frc.robot.Commands.IntakeCommands.IntakeCommand;
import frc.robot.Commands.IntakeCommands.IntakeRotation;
import frc.robot.Commands.ShooterCommands.SpinShooter;
import frc.robot.Commands.SwerveCommands.TeleopDrive;
import frc.robot.Commands.Transport.NeckEndToShooter;
import frc.robot.Commands.Transport.TransportStorage;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.Swerve.AutoBuilderWrapper;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Utils.ShooterUtils.SpeedCalculators.SpeedByDashboardSupplier;
import frc.robot.Subsystems.Climber;
import frc.robot.Subsystems.intake.Intake;
import frc.robot.Subsystems.intake.IntakeAxis;
import frc.robot.Subsystems.NeckTransporter;
import frc.robot.Subsystems.StorageTransporter;
import frc.robot.Subsystems.Turret;

@SuppressWarnings("unused")

public class RobotContainer {

	private CommandXboxController mDriverController;
	private CommandXboxController mMechController;

	/* Subsystems */

	private final Swerve mSwerve;
	// public final SysidSwerve mSwerve; // Use this for sysid testing

	private final Shooter mShooter;
	private final Turret mTurret;
	private final Intake mIntake;
	private final IntakeAxis mIntakeAxis;
	private final Climber mClimber;
	private final StorageTransporter mStorageTransporter;
	private final NeckTransporter mNeckTransport;

	private void configureDefaultCommands() {
		mSwerve.setDefaultCommand(
				new TeleopDrive(
						mSwerve,
						() -> mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kStrafeAxis),
						() -> mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kTranslationAxis),
						() -> -mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kRotationAxis),
						() -> mDriverController.leftBumper().getAsBoolean()));

		// mTurret.setDefaultCommand(Rotate.rotate(mTurret,
		// TurretConstants.FieldConstants.kHubMiddle,
		// () -> mSwerve.getSwerveDrivePoseEstimator()));

		// All of the following are for on robot testing purposes, remove them / comment
		// them after.

		mShooter.setDefaultCommand(
				Commands.either(SpinShooter.DutyCycleOutspeedSupllierRotation(mShooter, mMechController::getLeftY),
						SpinShooter.VelocityVoltageSpeedSupplierCommand(mShooter,
								new SpeedByDashboardSupplier(DashboardConstants.ShooterConstants.kSetShooterRps)),
						() -> {
							System.out.println("if spining : probably using Duty Cycle control");
							return mMechController.getLeftY() > ShooterConstants.Tolerance.kFeedForward;
						}));
		mTurret.setDefaultCommand(Rotate.rotate(() -> {
			return mMechController.getRightTriggerAxis() - mMechController.getLeftTriggerAxis();
		}, mTurret));
		mIntake.setDefaultCommand(Commands.either(IntakeRotation.rotateIntake(mIntakeAxis, mMechController::getRightX),
				Commands.runOnce(() -> mIntake.idle(), mIntake), () -> Math.abs(
						mMechController
								.getRightX()) > IntakeConstants.IntakeAxisConstants.AxisMotorSlotConfigs.SlotConfigs.slot0Configs.kS));
		// Todo : implement the next command : IntakeRotation.rotateIntake(mIntakeAxis ,
		// new
		// SpeedByDashboardSupplier(DashboardConstants.IntakeConstants.kSetIntakeExtensionAngle));

	}

	public Command getAutonomousCommand() {
		return new PathPlannerAuto(m_AutoChooserGame.getSelected());
	}

	// Pose2d targetPose = new Pose2d(1, -15, Rotation2d.fromDegrees(0));s

	public RobotContainer() {

		mDriverController = new CommandXboxController(RobotMap.ControllerMap.DriveController.kDriverControllerPort);
		mMechController = new CommandXboxController(
				RobotMap.ControllerMap.MechanismController.kMechanisemControllerPort);

		/* Subsystems */

		mSwerve = new Swerve();
		// mSwerve = new SysidSwerve();		// Use this for sysid testing
											// comment the first one when testing Sysid Since it won't work otherwise it
											// will declare 2 motors on same port

		mShooter = new Shooter();
		mIntake = new Intake();
		mIntakeAxis = new IntakeAxis();
		mTurret = new Turret();
		mClimber = new Climber();
		mStorageTransporter = new StorageTransporter();
		mNeckTransport = new NeckTransporter();

		AutoBuilderWrapper.ConfigureAutoBuilder(mSwerve);
		setNamedCommands();
		configureAutoSelector();
		configureDefaultCommands();
		configureButtonBindings();
	}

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
	
			// mTurret.setDefaultCommand(Rotate.rotate(mTurret, TurretConstants.FieldConstants.kHubMiddle,
					// () -> mSwerve.getSwerveDrivePoseEstimator()));

					mShooter.setDefaultCommand(SpinShooter.DutyCycleOutspeedSupllierRotation(mShooter, mMechController::getLeftY));

	
		}
	
		public Command getAutonomousCommand() {
			return mAutoChooser.getSelected();
		}
	
		// Pose2d targetPose = new Pose2d(1, -15, Rotation2d.fromDegrees(0));
	
		public RobotContainer() {
	
			mDriverController = new CommandXboxController(RobotMap.ControllerMap.DriveController.kDriverControllerPort);
			mMechController = new CommandXboxController(
					RobotMap.ControllerMap.MechanismController.kMechanisemControllerPort);
	
			/* Subsystems */
	
			mSwerve = new Swerve();
			// mSwerve = new SysidSwerve();		// Use this for sysid testing
												// comment the first one when testing Sysid Since it won't work otherwise it
												// will declare 2 motors on same port
	
			mShooter = new Shooter();
			mIntake = new Intake();
			mIntakeAxis = new IntakeAxis();
			mTurret = new Turret();
			mClimber = new Climber();
			mStorageTransporter = new StorageTransporter();
			mNeckTransport = new NeckTransporter();
	
			AutoBuilderWrapper.ConfigureAutoBuilder(mSwerve);
			setNamedCommands();
			configureAutoChooser();
			configureDefaultCommands();
			configureButtonBindings();
		}
	
		/* Chooses an auto for Path Planner */
		private void configureAutoChooser() {
			mAutoChooser = AutoBuilderWrapper.getAutoChooser();

			SmartDashboard.putData(DashboardConstants.kAutoKey, mAutoChooser);
		/* Game Autos */

		mAutoChooser.addOption(AutoConstants.AutoNameKeyConstants.kMoveForwardKey, 
				new PathPlannerAuto(AutoConstants.AutoNameConstants.kMoveForwardName));
	}

	private void setNamedCommands() {
	}

	public void configureButtonBindings() {

		/* Driver Controller Buttons */ 

		mDriverController.start().onTrue(Commands.runOnce(() -> mSwerve.zeroHeading()));

		/* Mechanic Controller Buttons */ 

		mMechController.leftBumper().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed));

		mMechController.y().whileTrue(
				Commands.either(SpinShooter.VelocityVoltageSpeedSupplierCommand(mShooter, () -> 5),
						SpinShooter.DutyCycleOutspeedSupllierRotation(mShooter, mMechController::getRightY),
						() -> {
							System.out.println("Using Velocity Voltage Control");
							return mMechController.getRightY() < ShooterConstants.Tolerance.kFeedForward;
						}));

		mMechController.a().whileTrue(new NeckEndToShooter(mNeckTransport, 3).alongWith(new TransportStorage(mStorageTransporter)));
		mMechController.x().whileTrue(new IntakeCommand(mIntake, ()-> 0.4));

		// mMechController.x().whileTrue(new RunCommand(() -> mStorageTransporter.transportStorage(1), mStorageTransporter));

		// mMechController.b().whileTrue(new TransportToNeckEnd(mNeckTransport));

		// mMechController.x().whileTrue(new TransportStorage(mStorageTransporter));

		// mMechController.y().whileTrue(new Climb(mClimber, 900));
		// mMechController.leftBumper().whileTrue(new Climb(mClimber, 0));
	
		// mMechController.start().whileTrue(Rotate.rotateToBase(mTurret));

		//mMechController.povLeft().onTrue(Rotate.rotate(-0.2, mTurret));
		//mMechController.povRight().onTrue(Rotate.rotate(0.2, mTurret));
		//mMechController.povDown().onTrue(Rotate.rotate(0, mTurret));

		mMechController.back().whileTrue(IntakeRotation.foldIntakeAxis(mIntakeAxis));

		mMechController.rightBumper().whileTrue(
				IntakeRotation.rotateIntakeToPosition(mIntakeAxis, IntakeConstants.IntakeAxisConstants.kExtendedAngle));

		mMechController.povLeft().whileTrue(new RunCommand(() -> {
			mIntakeAxis.foldIntake(-0.05);
		}, mIntakeAxis));
		
		mMechController.povRight().whileTrue(new RunCommand(() -> {
			mIntakeAxis.foldIntake(0.05);
		}, mIntakeAxis));

		mMechController.start().whileTrue(SpinShooter.VelocityVoltageSpeedSupplierCommand(mShooter,
				new SpeedByDashboardSupplier(DashboardConstants.ShooterConstants.kSetShooterRps)));

	}
}
