  // Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Commands.TurretCommands.Rotate;

/**
 * The VM is configured to automatically run this class, and to call the
 * functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the
 * name of this class or
 * the package after creating this project, you must also update the
 * build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {

  private Command m_autonomousCommand;

  private RobotContainer m_robotContainer;

  private static EventLoop m_eventLoop = new EventLoop();

  /*
   * AdvantageScope calibration outputs (the NetworkTables equivalent of
   * Logger.recordOutput; this project does not use the AdvantageKit library).
   * Number of poses must match the number of components in the robot config.json.
   */
  private static final int kModelComponentCount = 3; // model_0 climber, model_1 turret, model_2 intake
  private final StructPublisher<Pose2d> m_robotPosePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("RobotPose", Pose2d.struct).publish();
  private final StructArrayPublisher<Pose3d> m_zeroedComponentPosesPublisher = NetworkTableInstance.getDefault()
      .getStructArrayTopic("ZeroedComponentPoses", Pose3d.struct).publish();
  private final StructArrayPublisher<Pose3d> m_finalComponentPosesPublisher = NetworkTableInstance.getDefault()
      .getStructArrayTopic("FinalComponentPoses", Pose3d.struct).publish();

  /** Step 2/4 of the AdvantageScope calibration: zeroed robot pose and zeroed component poses. */
  private void publishCalibrationPoses() {
    m_robotPosePublisher.set(new Pose2d());

    Pose3d[] zeroed = new Pose3d[kModelComponentCount];
    java.util.Arrays.fill(zeroed, new Pose3d());
    m_zeroedComponentPosesPublisher.set(zeroed);

    // Step 6 demo: component 0 swings about its pivot so you can confirm the axis and origin.
    Pose3d[] finalPoses = new Pose3d[kModelComponentCount];
    java.util.Arrays.fill(finalPoses, new Pose3d());
    finalPoses[0] = new Pose3d(-0.238, 0.0, 0.298, new Rotation3d(0.0, Math.sin(Timer.getTimestamp()) - 1.0, 0.0));
    m_finalComponentPosesPublisher.set(finalPoses);
  }

  public static EventLoop getEventLoop() {
    return m_eventLoop;
  }

  /**
   * This function is run when the robot is first started up and should be used
   * for any
   * initialization code.
   */
  @Override
  public void robotInit() {
    // Instantiate our RobotContainer. This will perform all our button bindings,
    // and put our
    // autonomous chooser on the dashboard.
    if (isSimulation()) {
      edu.wpi.first.wpilibj.DataLogManager.start("logs");
      edu.wpi.first.wpilibj.DriverStation.startDataLog(
          edu.wpi.first.wpilibj.DataLogManager.getLog(), true);
    }
    m_robotContainer = new RobotContainer();

  }

  /**
   * This function is called every robot packet, no matter the mode. Use this for
   * items like
   * diagnostics that you want ran during disabled, autonomous, teleoperated and
   * test.
   *
   * <p>
   * This runs after the mode specific periodic functions, but before LiveWindow
   * and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    if (isSimulation()) {
      publishCalibrationPoses();
    }

    // Runs the Scheduler. This is responsible for polling buttons, adding
    // newly-scheduled
    // commands, running already-scheduled commands, removing finished or
    // interrupted commands,
    // and running subsystem periodic() methods. This must be called from the
    // robot's periodic
    // block in order for anything in the Command-based framework to work.
    m_eventLoop.poll();

    CommandScheduler.getInstance().run();
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
  }

  @Override
  public void disabledPeriodic() {
  }

  /**
   * This autonomous runs the autonomous command selected by your
   * {@link RobotContainer} class.
   */

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();
    m_robotContainer.resetAll().schedule();

    if (m_autonomousCommand != null) {
      m_autonomousCommand.schedule();
    }
  }

  @Override
  public void autonomousPeriodic() {
  }

  @Override
  public void autonomousExit() {
  }

  

  @Override
  public void teleopInit() {
    m_robotContainer.resetAll().schedule();

    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {
    
  }

  @Override
  public void teleopExit() {
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {
  }


  @Override
  public void simulationPeriodic() {
    if (m_robotContainer != null) m_robotContainer.updateSimulation();
  }
}
