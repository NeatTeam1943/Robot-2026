package frc.robot.Utils;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Utils.LimelightHelpers;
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
            LimelightHelpers.SetRobotOrientation(camName, yaw, 0.0, 0.0, 0.0, 0.0, 0.0);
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
        if (distanceToTag > VisionConstants.kMaxTagDistance) {
            return false;
        }

        return true;
    }

    private void logVisionData(LimelightHelpers.PoseEstimate estimate, String camName) {
        if (VisionConstants.kEnableVisionLogging) {
            SmartDashboard.putString("Vision/" + camName + "/Pose", estimate.pose.toString());
            SmartDashboard.putNumber("Vision/" + camName + "/TagCount", estimate.tagCount);
            if (estimate.rawFiducials.length > 0) {
                SmartDashboard.putNumber("Vision/" + camName + "/Ambiguity", estimate.rawFiducials[0].ambiguity);
            }
        }
    }

    public static class VisionMeasurement {
        public final Pose2d pose;
        public final double timestampSeconds;
        public final String cameraName;

        public VisionMeasurement(Pose2d pose, double timestampSeconds, String cameraName) {
            this.pose = pose;
            this.timestampSeconds = timestampSeconds;
            this.cameraName = cameraName;
        }
    }
}
