package frc.robot;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.hardware.TalonFX;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.RobotMap.ControllerMap;
import frc.robot.Commands.IntakeCommands.IntakeCommand;
import frc.robot.Commands.ShooterCommands.SpinShooter;
import frc.robot.Commands.SwerveCommands.TeleopDrive;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.Math.SpeedCalculators.SpeedByDashboardSupplier;
import frc.robot.Utils.Math.SpeedCalculators.SpeedByTagSupplier;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Subsystems.Shooter;
import frc.robot.Subsystems.Swerve.AutoBuilderWrapper;
import frc.robot.Subsystems.Swerve.Swerve;
import frc.robot.Subsystems.intake.IntakeAxis;
import edu.wpi.first.wpilibj2.command.button.Trigger;

@SuppressWarnings("unused")

public class RobotContainer {

	private CommandXboxController mDriverController;
	private CommandXboxController mMechController;

	/* Mechanism buttons */

	/* Subsystems */
	private final Swerve mSwerve;
	// public final SysidSwerve mSwerve; //use this for sysid testing
	private final Shooter mShooter;
	public final IntakeAxis mIntakeAxis;
	private void configureDefaultCommands() {
		mSwerve.setDefaultCommand(
				new TeleopDrive(
						mSwerve,
						() -> mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kStrafeAxis),
						() -> mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kTranslationAxis),
						() -> -mDriverController.getRawAxis(RobotMap.ControllerMap.DriveController.kRotationAxis),
						() -> mDriverController.leftBumper().getAsBoolean()));

		mShooter.setDefaultCommand(Commands.either(
				SpinShooter.DutyCycleOutspeedSupllierRotation(mShooter, mMechController::getLeftY),
				SpinShooter.VelocityVoltageSpeedSupplierCommand(mShooter,
						new SpeedByDashboardSupplier(DashboardConstants.ShooterConstants.kSetShooterRps)),
				() -> mMechController.getLeftY() > ShooterConstants.Tolerance.kFeedForward));
						
	}

	public Command getAutonomousCommand() {
		return new PathPlannerAuto(m_AutoChooserGame.getSelected());
	}

	// Pose2d targetPose = new Pose2d(1, -15, Rotation2d.fromDegrees(0));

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
		mIntakeAxis = new IntakeAxis();
		
		AutoBuilderWrapper.ConfigureAutoBuilder(mSwerve);
		setNamedCommands();
		configureAutoSelector();
		configureDefaultCommands();
		configureButtonBindings();
	}

	// Path Planner
	public SendableChooser<PathPlannerAuto> m_AutoChooserGame;

	// Chosses an auto for Path Planner
	private void configureAutoSelector() {
		m_AutoChooserGame = new SendableChooser<PathPlannerAuto>();

		// Game Autos

		m_AutoChooserGame.setDefaultOption(AutoConstants.AutoNameKeyConstants.kNoneKey, null);
		m_AutoChooserGame.addOption(AutoConstants.AutoNameKeyConstants.kMoveForwardKey,
				new PathPlannerAuto(AutoConstants.AutoNameKeyConstants.AutoNameConstants.kMoveForwardName));

		SmartDashboard.putData(DashboardConstants.kAutoKey, m_AutoChooserGame);
	}

	private void setNamedCommands() {
	}

	public void configureButtonBindings() {
		mDriverController.start().onTrue(new InstantCommand(() -> {
			mSwerve.zeroHeading();
		}));

		// Mechanism bindings:
		// Left bumper: run the designated (tag-based) velocity-to-hub command while held
		mMechController.leftBumper().whileTrue(
			SpinShooter.DesignetedVelocityToHubCommand(mShooter, new SpeedByTagSupplier(mSwerve::getPose)));

		// Right bumper: while held, run velocity/voltage supplier using left stick Y as the control input
		mMechController.rightBumper().whileTrue(
			SpinShooter.VelocityVoltageSpeedSupplierCommand(mShooter, () -> mMechController.getLeftY()));

		// Right trigger: while held, run a direct shoot using the right stick Y as the duty input
		mMechController.rightTrigger().whileTrue(Commands.run(() -> mShooter.shoot(mMechController.getRightY()), mShooter));

	}
}
