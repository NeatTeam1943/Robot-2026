package frc.robot.Utils;
// package frc.robot.Subsystems.Swerve;

// import com.ctre.phoenix6.StatusSignal;
// import com.ctre.phoenix6.hardware.Pigeon2;

// import edu.wpi.first.math.VecBuilder;
// import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
// import edu.wpi.first.units.measure.AngularVelocity;
// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// import frc.robot.LimelightHelpers;
// import frc.robot.RobotMap;

// public class SwerveUtils {

//         public static int isValidPoseUpdate(LimelightHelpers.PoseEstimate megaTagPoseEstimation,
//                         LimelightHelpers.PoseEstimate megaTag2PoseEstimate, SwerveDrivePoseEstimator poseEstimator,
//                         Double Deg) {

//                 int doUpdate = 2;
//                 if (megaTag2PoseEstimate != null) {
//                         LimelightHelpers.SetRobotOrientation(RobotMap.VisionMap.klimelightName,
//                                         poseEstimator.getEstimatedPosition().getRotation().getDegrees(), 0, 0, 0, 0, 0);
//                         if (Math.abs(Deg) > 720) {
//                                 doUpdate = 1;
//                         }
//                         if (megaTag2PoseEstimate.tagCount != 0) {
//                                 doUpdate = 1;
//                         }
//                 }
//                 else{
//                         doUpdate = 1;
//                 }

//                 if (megaTagPoseEstimation != null && doUpdate != 2) {
//                         if (megaTagPoseEstimation.tagCount == 1 && megaTagPoseEstimation.rawFiducials.length == 1) {
//                                 if (megaTagPoseEstimation.rawFiducials[0].ambiguity > .7) {
//                                         doUpdate = 0;
//                                 }
//                                 if (megaTagPoseEstimation.rawFiducials[0].distToCamera > 3) {
//                                         doUpdate = 0;
//                                 }
//                         }
//                         if (megaTagPoseEstimation.tagCount == 0) {
//                                 doUpdate = 0;
//                         }
//                 }
//                 return doUpdate;

//         }

//         public static void megaTagPoseEstimator(SwerveDrivePoseEstimator poseEsitamtor, Pigeon2 gyro) {

//                 LimelightHelpers.PoseEstimate mt1 = LimelightHelpers
//                                 .getBotPoseEstimate_wpiBlue(RobotMap.VisionMap.klimelightName);
//                 LimelightHelpers.PoseEstimate mt2 = LimelightHelpers
//                                 .getBotPoseEstimate_wpiBlue_MegaTag2(RobotMap.VisionMap.klimelightName);
//                 int isValidPose = isValidPoseUpdate(mt1, mt2, poseEsitamtor, gyro.getAngularVelocityXDevice().getValueAsDouble());
//                 if (isValidPose == 2) {
//                         poseEsitamtor.setVisionMeasurementStdDevs(VecBuilder.fill(.7,.7,9999999));
//                         poseEsitamtor.addVisionMeasurement(mt2.pose, mt2.timestampSeconds);
//                 }
//                 else if(isValidPose == 1){
//                         poseEsitamtor.setVisionMeasurementStdDevs(VecBuilder.fill(.7,.7,9999999));
//                         poseEsitamtor.addVisionMeasurement(mt1.pose , mt1.timestampSeconds);
//                 }
//                 System.out.println("help");
//                 SmartDashboard.putString("mt1 - ", mt1.pose.toString());
//                 SmartDashboard.putString("mt2 - ", mt2.pose.toString());
//                 SmartDashboard.putString("poseEsitamtor - ", poseEsitamtor.getEstimatedPosition().toString());
//         }
// }
