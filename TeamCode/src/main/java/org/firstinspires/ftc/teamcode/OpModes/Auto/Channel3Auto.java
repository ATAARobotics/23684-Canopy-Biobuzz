package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 3 route: shoot the preload from the channel 3 start, collect the audience flower, shoot
 * from the top of channel 3 (approach curves through the red lane so it never crosses the HIVE
 * frame), transit to the red-scoring transit point so the garden leg does not cut the frame's
 * red-scoring corner, collect the garden, dogleg to larger X at the audience flower leave pose
 * before the second channel 3 approach (so that curve does not graze the audience flower), shoot
 * from channel 3 again, and park audience.
 */
public abstract class Channel3Auto extends MainAuto {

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
		addStep(AutoStates.transitRedScoring);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToAudienceFlowerLeaveKeepHeading);
		addStep(AutoStates.goToShootChannel3);
		addStep(AutoStates.parkAudienceDirect);
	}
}
