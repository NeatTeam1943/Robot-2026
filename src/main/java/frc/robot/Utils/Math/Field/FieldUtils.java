// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Utils.Math.Field;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.Constants.AllianceSide;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Utils.DriverStationUtil;
import frc.robot.Utils.Math.Field.FieldMath.AngleTransform;

/** Add your docs here. */
public class FieldUtils {
	public static Translation2d getHubMiddle() {
		return getAllianceRelative(FieldConstants.HUB_MIDDLE);
	}

	public static Translation2d getDepotMiddle() {
		return getAllianceRelative(FieldConstants.DEPOT_MIDDLE);
	}

	public static Translation2d getOutpostMiddle() {
		return getAllianceRelative(FieldConstants.OUTPOST_MIDDLE);
	}

	public static Translation2d getTowerMiddle() {
		return getAllianceRelative(FieldConstants.TOWER_MIDDLE);
	}

	public static Translation2d getTrenchMiddle(AllianceSide side) {
		return getAllianceRelative(switch (side) {
			case DEPOT -> FieldConstants.DEPOT_TRENCH_MIDDLE;
			case OUTPOST -> FieldConstants.OUTPOST_TRENCH_MIDDLE;
		});
	}

	public static Translation2d getBumpMiddle(AllianceSide side) {
		return getAllianceRelative(switch (side) {
			case DEPOT -> FieldConstants.DEPOT_BUMP_MIDDLE;
			case OUTPOST -> FieldConstants.OUTPOST_BUMP_MIDDLE;
		});
	}
	
	public static Pose2d getAllianceRelative(Pose2d pose2d) {
		return new Pose2d(getAllianceRelative(pose2d.getTranslation()), getAllianceRelative(pose2d.getRotation()));
	}

	public static Translation2d getAllianceRelative(Translation2d translation) {
		return DriverStationUtil.isFieldConventionAlliance() ? translation : FieldMath.mirror(translation, true, true);
	}

	public static Rotation2d getAllianceRelative(Rotation2d rotation) {
		return DriverStationUtil.isFieldConventionAlliance() ? rotation
				: FieldMath.transformAngle(rotation, AngleTransform.INVERT);
	}

	public static Pose3d getAllianceRelative(Pose3d pose) {
		return new Pose3d(getAllianceRelative(pose.getTranslation()), getAllianceRelative(pose.getRotation()));
	}

	public static Translation3d getAllianceRelative(Translation3d translation) {
		return DriverStationUtil.isFieldConventionAlliance() ? translation : FieldMath.mirror(translation, true, true);
	}

	public static Rotation3d getAllianceRelative(Rotation3d rotation) {
		return DriverStationUtil.isFieldConventionAlliance()
				? rotation
				: FieldMath.transformAngle(rotation, AngleTransform.KEEP, AngleTransform.KEEP, AngleTransform.INVERT);
	}
}
