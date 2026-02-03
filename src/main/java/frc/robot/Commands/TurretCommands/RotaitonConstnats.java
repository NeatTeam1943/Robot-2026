package frc.robot.Commands.TurretCommands;

import edu.wpi.first.math.geometry.Translation2d;

public class RotaitonConstnats {

    public static final double kXyP = 0.0367;
    public static final double kXyI = 0;
    public static final double kXyD = 0;

    public static final double kXyAngleThreshold = 1;

    public static final Translation2d kHubMiddle = new Translation2d(4.62 , 4.03); // in meters

    public static final double kJoystickDeadBand = 0.05;
}
