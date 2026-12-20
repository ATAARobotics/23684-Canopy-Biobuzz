package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 2 route ending in the scoring park instead of the audience park: shoot the preload,
 * collect the audience flower, shoot from the top of channel 2, collect the garden, shoot from
 * channel 2 again, and park on the scoring side.
 */
public abstract class Channel2ScoringParkAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel2;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.pickFromFlowerAudienceDirect);
		addStep(AutoStates.goToShootChannel2);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToShootChannel2);
		addStep(AutoStates.parkScoring);
	}
}
