// package frc.robot.Utils;

// import com.ctre.phoenix6.hardware.Pigeon2;
// import edu.wpi.first.math.VecBuilder;
// import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import frc.robot.RobotMap;
// import frc.robot.Constants.SwerveConstants;

// public class SwerveUtils {

//         public static int isValidPoseUpdate(LimelightHelpers.PoseEstimate megaTagPoseEstimation,
//                         LimelightHelpers.PoseEstimate megaTag2PoseEstimate, SwerveDrivePoseEstimator poseEstimator,
//                         Double degree) {

//                 int updateStatus = 2; // 0 = no update, 1 = update with megaTagPoseEstimation, 2 = update with
//                                       // megaTag2PoseEstimate
//                 if (megaTag2PoseEstimate != null) {
//                         LimelightHelpers.SetRobotOrientation(RobotMap.VisionMap.klimelightName,
//                                         poseEstimator.getEstimatedPosition().getRotation().getDegrees(),
//                                         SwerveConstants.PoseConstants.kPitch, SwerveConstants.PoseConstants.kPitch,
//                                         SwerveConstants.PoseConstants.kPitch, SwerveConstants.PoseConstants.kPitch,
//                                         SwerveConstants.PoseConstants.kPitch);
//                         if (Math.abs(degree) > 720) {
//                                 updateStatus = 1;
//                         }
//                         if (megaTag2PoseEstimate.tagCount != 0) {
//                                 updateStatus = 1;
//                         }
//                 } else {
//                         updateStatus = 1;
//                 }

//                 if (megaTagPoseEstimation != null && updateStatus != 2) {
//                         if (megaTagPoseEstimation.tagCount == 1 && megaTagPoseEstimation.rawFiducials.length == 1) {
//                                 if (megaTagPoseEstimation.rawFiducials[0].ambiguity > .7) {
//                                         updateStatus = 0;
//                                 }
//                                 if (megaTagPoseEstimation.rawFiducials[0].distToCamera > 3) {
//                                         updateStatus = 0;
//                                 }
//                         }
//                         if (megaTagPoseEstimation.tagCount == 0) {
//                                 updateStatus = 0;
//                         }
//                 }
//                 return updateStatus;

//         }

//         public static void megaTagPoseEstimator(SwerveDrivePoseEstimator poseEsitamtor, Pigeon2 gyro) {

//                 LimelightHelpers.PoseEstimate mt1 = LimelightHelpers
//                                 .getBotPoseEstimate_wpiBlue(RobotMap.VisionMap.klimelightName);
//                 LimelightHelpers.PoseEstimate mt2 = LimelightHelpers
//                                 .getBotPoseEstimate_wpiBlue_MegaTag2(RobotMap.VisionMap.klimelightName);
//                 int isValidPose = isValidPoseUpdate(mt1, mt2, poseEsitamtor,
//                                 gyro.getAngularVelocityXDevice().getValueAsDouble());
//                 if (isValidPose == 2) {
//                         poseEsitamtor.setVisionMeasurementStdDevs(VecBuilder.fill(.7, .7, 9999999));
//                         poseEsitamtor.addVisionMeasurement(mt2.pose, mt2.timestampSeconds);
//                 } else if (isValidPose == 1) {
//                         poseEsitamtor.setVisionMeasurementStdDevs(VecBuilder.fill(.7, .7, 9999999));
//                         poseEsitamtor.addVisionMeasurement(mt1.pose, mt1.timestampSeconds);
//                 }
//                 SmartDashboard.putString("mt1 - ", mt1.pose.toString());
//                 SmartDashboard.putString("mt2 - ", mt2.pose.toString());
//                 SmartDashboard.putString("poseEsitamtor - ", poseEsitamtor.getEstimatedPosition().toString());
//         }
// }
