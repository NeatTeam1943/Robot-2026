package frc.robot.Utils;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DashboardConstants;
import frc.robot.Constants.VisionConstants;

public class VisionManager {

    private final String[] cameraNames;
    private final double[] ambiguityThresholds;

    public VisionManager(String[] cameraNames, double[] ambiguityThresholds) {
        this.cameraNames = cameraNames;
        this.ambiguityThresholds = ambiguityThresholds;
    }

    public void setRobotOrientation(Rotation2d gyroYaw) {
        double yaw = gyroYaw.getDegrees();
        for (String camName : cameraNames) {
            LimelightHelpers.SetRobotOrientation(camName, yaw,
                    VisionConstants.kYawRate, VisionConstants.kPitch, VisionConstants.kPitchRate, VisionConstants.kRoll,
                    VisionConstants.kRollRate);
        }
    }

    public List<VisionMeasurement> getVisionMeasurements() {
        List<VisionMeasurement> measurements = new ArrayList<>();

        for (int i = 0; i < cameraNames.length; i++) {
            String camName = cameraNames[i];
            LimelightHelpers.PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(camName);

            if (isValidMeasurement(mt2, i)) {
                measurements.add(new VisionMeasurement(mt2.pose, mt2.timestampSeconds, camName));
                logVisionData(mt2, camName);
            }
        }

        return measurements;
    }

    private boolean isValidMeasurement(LimelightHelpers.PoseEstimate estimate, int cameraIndex) {
        if (estimate == null || estimate.tagCount <= 0) {
            return false;
        }

        double ambiguityThreshold = ambiguityThresholds[cameraIndex];
        if (estimate.rawFiducials.length > 0 && estimate.rawFiducials[0].ambiguity > ambiguityThreshold) {
            return false;
        }

        double distanceToTag = estimate.pose.getTranslation().getNorm();
        return (distanceToTag < VisionConstants.kMaxTagDistance);
    }

    private void logVisionData(LimelightHelpers.PoseEstimate estimate, String camName) {
        if (VisionConstants.kEnableVisionLogging) {
            SmartDashboard.putString(DashboardConstants.VisionConstants.kVisionKey + camName
                    + DashboardConstants.VisionConstants.kPoseKey, estimate.pose.toString());
            SmartDashboard.putNumber(DashboardConstants.VisionConstants.kVisionKey + camName
                    + DashboardConstants.VisionConstants.kTagCountKey, estimate.tagCount);
            if (estimate.rawFiducials.length > 0) {
                SmartDashboard.putNumber(DashboardConstants.VisionConstants.kVisionKey + camName
                        + DashboardConstants.VisionConstants.kAmbiguityKey, estimate.rawFiducials[0].ambiguity);
            }
        }
    }

    public static class VisionMeasurement {
        public final Pose2d pose;
        public final double timeStampSeconds;
        public final String cameraName;

        public VisionMeasurement(Pose2d pose, double timestampSeconds, String cameraName) {
            this.pose = pose;
            this.timeStampSeconds = timestampSeconds;
            this.cameraName = cameraName;
        }
    }
}
