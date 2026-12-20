package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 2 route that takes the scoring flower instead of the audience flower: shoot the preload,
 * come north through the audience flower leave pose to the west-lane point north of the frame
 * first (entering the scoring-flower sub straight from the channel start would cut across the
 * HIVE frame, on the mirrored side in particular), collect+shoot at the scoring flower (the
 * shoot is inside that sub), transit to
 * the west-lane point again so the garden leg clears the frame corner, collect the garden,
 * shoot from channel 2, and park audience.
 */
public abstract class Channel2ScoringFlowerAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel2;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.goToAudienceFlowerLeave);
		addStep(AutoStates.transitWestLaneNorth);
		addStep(AutoStates.pickFromFlowerScoring);
		addStep(AutoStates.transitWestLaneNorth);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToShootChannel2);
		addStep(AutoStates.parkAudienceDirect);
	}
}
