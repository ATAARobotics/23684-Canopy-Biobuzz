package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 1 route: the channel 2 route with the lane moved to channel 1. The shoot pose faces
 * audience-ward (the turret aims regardless), and both trips between the shoot pose and the garden
 * dogleg to larger X at the audience flower leave pose, so the drive never spins hugging the red
 * wall or sideswipes the audience flower. Use when the partner needs channel 2.
 */
public abstract class Channel1Auto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel1;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.pickFromFlowerAudienceDirect);
		addStep(AutoStates.goToShootChannel1);
		addStep(AutoStates.goToAudienceFlowerLeaveKeepHeading);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToAudienceFlowerLeaveKeepHeading);
		addStep(AutoStates.goToShootChannel1);
		addStep(AutoStates.parkAudienceDirect);
	}
}
