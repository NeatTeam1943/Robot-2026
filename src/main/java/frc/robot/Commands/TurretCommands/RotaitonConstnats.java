package frc.robot.Commands.TurretCommands;

import edu.wpi.first.math.geometry.Translation2d;

public class RotaitonConstnats {
    public static final double kRotationP = 0.0367;
    public static final double kRotationI = 0.0;
    public static final double kRotationD = 0.0;

    public static final double kRotationThreshold = 1;


    public static final double kXyP = 0.0365;
    public static final double kXyI = 0;
    public static final double kXyD = 0;

    public static final double kXyAngleThreshold = 4;

    public static final Translation2d kHubPosition = new Translation2d(4.62 , 4.03);

    public static final double kJoystickDeadBand = 0.05;
}
