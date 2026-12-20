package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 2 route with a blind-intake return: flower and garden as in Channel2Auto, then instead of
 * parking, cross back toward audience down channel 2 with the intake on the whole way (pollen that fell on the red side
 * of the HIVE), shoot whatever was scooped from the audience-end shoot pose, and park audience.
 */
public abstract class Channel2BlindReturnAuto extends MainAuto {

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
		addStep(AutoStates.blindCrossChannel2Audience);
		addStep(AutoStates.shoot);
		addStep(AutoStates.parkAudienceDirect);
	}
}
