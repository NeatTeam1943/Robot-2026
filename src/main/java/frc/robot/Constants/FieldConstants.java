package frc.robot.Constants;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Utils.DriverStationUtil;
import frc.robot.Utils.Math.Field.FieldMath;
import frc.robot.Utils.Math.Field.FieldMath.AngleTransform;

public class FieldConstants {

	public static final DriverStation.Alliance kRelativeFieldConventionAlliance = DriverStation.Alliance.Blue;

	public static boolean isFieldConventionAlliance() {
		return DriverStationUtil.getAlliance() == kRelativeFieldConventionAlliance;
	}

	public static final double kLengthMeters = 16.54048;
	public static final double kWidthMeters = 8.06958;

	public static final Translation2d kHubMiddle = new Translation2d(4.62, 4.03);
	public static final double kHubSideLengthMeters = 1.19;

	public static final Translation2d kFarLeftHubCorner = kHubMiddle.plus(new Translation2d(0.6, 0.6));

	public static final Translation2d kDepotMiddle = new Translation2d(0.31, 5.97);
	public static final double kDepotYAxisLengthMeters = 1.0668;
	public static final double kDepotXAxisLengthMeters = 0.6858;
	public static final double kTowerYAxisLengthMeters = 0.82;

	public static final Translation2d kOutpostMiddle = new Translation2d(0, 0.67);
	public static final Translation2d kTowerMiddle = new Translation2d(0.53, 3.75);
	public static final Translation2d kDepotTrenchMiddle = new Translation2d(4.62, 7.43);
	public static final Translation2d kOutpostTrenchMiddle = new Translation2d(4.62, 0.64);

	public static final Translation2d kDepotBumpMiddle = new Translation2d(4.62, 5.56);
	public static final Translation2d kOutpostBumpMiddle = new Translation2d(4.62, 2.51);

	public static final double kMaxHubYValue = getHubMiddle().getY() + kHubSideLengthMeters / 2;
	public static final double kMinHubYValue = getHubMiddle().getY() - kHubSideLengthMeters / 2;

	public static final double kAllianceStartLineXValue = 4.025;

	public static Translation2d getHubMiddle() {
		return getAllianceRelative(kHubMiddle);
	}

	public static Translation2d getFarLeftHubCorner() {
		return getAllianceRelative(kFarLeftHubCorner);
	}

	public static Translation2d getDepotMiddle() {
		return getAllianceRelative(kDepotMiddle);
	}

	public static Translation2d getOutpostMiddle() {
		return getAllianceRelative(kOutpostMiddle);
	}

	public static Translation2d getTowerMiddle() {
		return getAllianceRelative(kTowerMiddle);
	}

	public static Translation2d getTrenchMiddle(AllianceSide side) {
		return getAllianceRelative(switch (side) {
			case DEPOT -> kDepotTrenchMiddle;
			case OUTPOST -> kOutpostTrenchMiddle;
		});
	}

	public static Translation2d getBumpMiddle(AllianceSide side) {
		return getAllianceRelative(switch (side) {
			case DEPOT -> kDepotBumpMiddle;
			case OUTPOST -> kOutpostBumpMiddle;
		});
	}

	public static Pose2d getAllianceRelative(Pose2d pose2d) {
		return new Pose2d(getAllianceRelative(pose2d.getTranslation()), getAllianceRelative(pose2d.getRotation()));
	}

	public static Translation2d getAllianceRelative(Translation2d translation) {
		return isFieldConventionAlliance() ? translation : FieldMath.mirror(translation, true, true);
	}

	public static Rotation2d getAllianceRelative(Rotation2d rotation) {
		return isFieldConventionAlliance() ? rotation : FieldMath.transformAngle(rotation, AngleTransform.INVERT);
	}

	public static Pose3d getAllianceRelative(Pose3d pose) {
		return new Pose3d(getAllianceRelative(pose.getTranslation()), getAllianceRelative(pose.getRotation()));
	}

	public static Translation3d getAllianceRelative(Translation3d translation) {
		return isFieldConventionAlliance() ? translation : FieldMath.mirror(translation, true, true);
	}

	public static Rotation3d getAllianceRelative(Rotation3d rotation) {
		return isFieldConventionAlliance()
				? rotation
				: FieldMath.transformAngle(rotation, AngleTransform.KEEP, AngleTransform.KEEP, AngleTransform.INVERT);
	}

}