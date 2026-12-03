package frc.robot.Constants;

import Managers.ComponentRegistry.Axis;

public final class ClimberConstants {
    public final static double kClimbSpeed = 0.4;
    public final static double kP = 0.07;
    public final static double kI = 0.0;
    public final static double kD = 0.0;
    public final static double kClosedRotations = -0.9;
    public final static double kOpenedRotations = -1000.9; // TODO: tune these values after a reset encoder switch is
                                                           // added

    public final class ClimberSimConstants {

        public static final double kX = -0.53;
        public static final double kY = -0.215;
        public static final double kZ = 0.05;

        public static final Axis kClimberAxis = new Axis(kX, kY, kZ);
    }
}
