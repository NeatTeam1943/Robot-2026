package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.RobotMap.OperatorConstants;

public class RobotContainer {
  private final CommandXboxController mDriverController;

  public RobotContainer() {
    mDriverController = new CommandXboxController(OperatorConstants.kDriverControllerPort);
    
    
    configureBindings();
  }

  private void configureBindings() {
  }
  public Command getAutonomousCommand() {
    return null;  
  }
}
