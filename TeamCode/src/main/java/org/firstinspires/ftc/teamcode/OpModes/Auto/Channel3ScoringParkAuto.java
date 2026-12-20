package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 3 route ending in the scoring park instead of the audience park (see Channel3Auto).
 */
public abstract class Channel3ScoringParkAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel3;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.pickFromFlowerAudienceDirect);
		addStep(AutoStates.goToShootChannel3);
		addStep(AutoStates.transitWestLaneNorth);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToAudienceFlowerLeaveKeepHeading);
		addStep(AutoStates.goToShootChannel3);
		addStep(AutoStates.parkScoring);
	}
}
