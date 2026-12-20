package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 2 route (channel-2 branch, reimplemented on the FeedCoordinator API): shoot the preload
 * from the channel 2 start, collect the audience flower, shoot from the top of channel 2, collect
 * the garden, shoot from channel 2 again, and park on the audience side. Partner works the other
 * lanes without crossing this robot's west lane.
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
