package frc.robot.Utils.Math.SpeedCalculators;

import java.util.function.Supplier;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.Utils.ShooterUtils.SpeedSupplier;

public class SpeedByTagSupplier implements SpeedSupplier {
    private Supplier<Pose2d> mRobotPoseSupplier;

    public SpeedByTagSupplier(Supplier<Pose2d> robotPoseSupplier) {
        mRobotPoseSupplier = robotPoseSupplier;
    }

    public Pose2d getRobotPose() {
        return mRobotPoseSupplier.get();
    }

    public double getAsDouble(){
        return 0;
    }
}