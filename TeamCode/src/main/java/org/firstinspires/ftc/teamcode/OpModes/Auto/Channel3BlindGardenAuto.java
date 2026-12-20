package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 3 blind route plus the garden: blind cross and shoot as in Channel3BlindAuto, then
 * transit to the red-scoring transit point, collect the garden, shoot from channel 3
 * again, and park audience.
 */
public abstract class Channel3BlindGardenAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel3;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.blindCrossChannel3);
		addStep(AutoStates.shoot);
		addStep(AutoStates.transitRedScoring);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToAudienceFlowerLeaveKeepHeading);
		addStep(AutoStates.goToShootChannel3);
		addStep(AutoStates.parkAudienceDirect);
	}
}
