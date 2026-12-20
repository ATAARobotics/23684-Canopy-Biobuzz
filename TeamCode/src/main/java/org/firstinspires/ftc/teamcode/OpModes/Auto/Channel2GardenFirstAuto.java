package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 2 route with the garden first: shoot the preload, collect the garden while still on the
 * audience end, shoot from channel 2, come back toward audience for the audience flower, shoot from channel
 * 2 again, and park audience.
 */
public abstract class Channel2GardenFirstAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel2;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToShootChannel2);
		addStep(AutoStates.pickFromFlowerAudienceDirect);
		addStep(AutoStates.goToShootChannel2);
		addStep(AutoStates.parkAudienceDirect);
	}
}
