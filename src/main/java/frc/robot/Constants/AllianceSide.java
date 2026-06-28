package frc.robot.Constants;

public enum AllianceSide {

	DEPOT,
	OUTPOST;

	public AllianceSide getOppositeSide() {
		return switch (this) {
			case DEPOT -> OUTPOST;
			case OUTPOST -> DEPOT;
		};
	}

}