package frc.robot.Constants;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Utils.Math.Field.FieldUtils;

public class FieldConstans {

	public enum AllianceSide {
	DEPOT,
	OUTPOST;
	}
	
	public static final double kFieldLength = 16.54048; 
	public static final double kFieldWidth = 8.06958;

	public static final Translation2d kHubMiddle = new Translation2d(4.62, 4.03); 
	public static final double kHubSide = 1.19;

	public static final Translation2d kDepotMiddle = new Translation2d(0.31, 5.97);
	public static final double kDepotYAxis = 1.0668;
	public static final double kDepotXAxis = 0.6858;

	public static final Translation2d kOutpostMiddle = new Translation2d(0, 0.67);
	public static final Translation2d kTowerMiddle = new Translation2d(1.06, 3.75);
	public static final Translation2d kDepotTrenchMiddle = new Translation2d(4.62, 7.43);
	public static final Translation2d kOutpostTrenchMiddle = new Translation2d(4.62, 0.64);

	public static final Translation2d kDepotBumpMiddle = new Translation2d(4.62, 5.56);
	public static final Translation2d kOutpostBumpMiddle = new Translation2d(4.62, 2.51);

	public static final Pose2d kBehindGatePose = new Pose2d(kDepotBumpMiddle, MathConstants.kHalfCircle);
	public static final Pose2d kTowerPose = new Pose2d(kTowerMiddle, MathConstants.kHalfCircle);
	public static final Pose2d kOutpostGatePose = new Pose2d(kOutpostBumpMiddle, MathConstants.kHalfCircle);

	public static final double kMaxHubYValue = FieldUtils.getHubMiddle().getY() + kHubSide / 2;
	public static final double kMinHubYValue = FieldUtils.getHubMiddle().getY() - kHubSide / 2;

	public static final double kAllianceStartLineXValue = 4.025;
}
