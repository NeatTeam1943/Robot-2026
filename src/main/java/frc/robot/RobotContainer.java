package frc.robot;

import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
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
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.NeckTransportConstants;
import frc.robot.Constants.ShooterConstants;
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
	private final Shooter mShooter;
	private final Turret mTurret;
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

		mShooter.setDefaultCommand(Commands.either(
				SpinShooter.dutyCycleOutspeedSupplierRotation(mShooter,
						() -> mMechController.getLeftY() > 0.05 ? mMechController.getLeftY() : 0),
				SpinShooter.velocityVoltageSpeedSupplierCommand(mShooter,
						new SpeedByDashboardSupplier(DashboardConstants.ShooterConstants.kSetShooterRps)),
				() -> mMechController.getLeftY() > ShooterConstants.Tolerance.kFeedForward));

	}

	public Command getAutonomousCommand() {
		return mAutoChooser.getSelected();
	}

	public RobotContainer() {

		mDriverController = new CommandXboxController(RobotMap.ControllerMap.DriveController.kDriverControllerPort);
		mMechController = new CommandXboxController(
				RobotMap.ControllerMap.MechanismController.kMechanisemControllerPort);

		/* Subsystems */
		mSwerve = new Swerve();
		// mSwerve = new SysidSwerve(); // Use this for sysid testing
		// comment the first one when testing Sysid Since it won't work otherwise it
		// will declare 2 motors on same port

		mShooter = new Shooter();
		mIntake = new Intake();
		mIntakeAxis = new IntakeAxis();
		mTurret = new Turret();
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

		SmartDashboard.putData(DashboardConstants.kAutoKey, mAutoChooser);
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

		mMechController.leftBumper().whileTrue(
				new IntakeCommand(mIntake, () -> IntakeConstants.IntakeMotorConstants.IntakeMotorSpeeds.kIntakeSpeed));

		mMechController.a().onTrue(
				new NeckEndToShooter(mNeckTransport, NeckTransportConstants.kNumberOfBallsToShoot)
						.alongWith(new TransportStorage(mStorageTransporter)));
		mMechController.x().whileTrue(new IntakeCommand(mIntake, () -> 0.4));

		mMechController.b().whileTrue(new TransportToNeckEnd(mNeckTransport));

		mMechController.rightTrigger().onTrue(new Climb(mClimber, ClimberConstants.kClosedRotations));
		mMechController.leftTrigger().onTrue(new Climb(mClimber, ClimberConstants.kOpenedRotations));

		mMechController.povLeft().whileTrue(IntakeRotation.foldIntakeAxis(mIntakeAxis));

		mMechController.povRight()
				.whileTrue(IntakeRotation.rotateIntakeToPosition(mIntakeAxis, IntakeAxisConstants.kExtendedAngle));

		// Mechanism bindings:
		// Left bumper: run the designated (tag-based) velocity-to-hub command while
		// held

		mMechController.y().whileTrue(
				SpinShooter.designatedVelocityToHubCommand(mShooter, mSpeedByTagSupplier));
	}
}
