package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 2 route like the solo route, but shooting from inside channel 2 and parking on the
 * audience side, so a partner can work the other channels without crossing this robot's lane.
 */
public abstract class Channel2Auto extends MainAuto {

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
		addStep(AutoStates.parkAudienceDirect);
	}
}
