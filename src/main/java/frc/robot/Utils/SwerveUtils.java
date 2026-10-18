package frc.robot.Utils;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.VisionConstants;

public class SwerveUtils {
        public static void megaTagPoseEstimator(SwerveDrivePoseEstimator poseEstimator, Pigeon2 gyro) {
                for (String llName : VisionConstants.kCameraNames) {

                        // 1. Feed orientation data into the Limelight instance
                        LimelightHelpers.SetRobotOrientation(llName, gyro.getYaw().getValueAsDouble(), 0, 0, 0, 0, 0);

                        // 2. Check if the camera sees any targets before processing a pose
                        if (LimelightHelpers.getTV(llName)) {
                                if (LimelightHelpers.getT2DArray(llName)[1] > 1) {
                                        LimelightHelpers.PoseEstimate mt2 = LimelightHelpers
                                                        .getBotPoseEstimate_wpiBlue_MegaTag2(llName);

                                        // 3. Reject bad fallback poses
                                        if (mt2.pose.getX() != 0.0 || mt2.pose.getY() != 0.0) {
                                                poseEstimator.setVisionMeasurementStdDevs(
                                                                VecBuilder.fill(.7, .7, 9999999));
                                                poseEstimator.addVisionMeasurement(mt2.pose, mt2.timestampSeconds);

                                                SmartDashboard.putString(
                                                                DashboardConstants.SwerveKeyConstants.kMt2Key + llName,
                                                                mt2.pose.toString());
                                        }
                                }
                        }
                }

                SmartDashboard.putString(DashboardConstants.SwerveKeyConstants.kPoseEstimatorKey,
                                poseEstimator.getEstimatedPosition().toString());
        }
}
