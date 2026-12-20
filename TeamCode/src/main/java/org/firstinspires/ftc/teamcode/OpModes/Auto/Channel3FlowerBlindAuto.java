package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 3 route that collects the audience flower first, repositions to the audience leave pose
 * audience-side of the frame, then blind-crosses toward scoring down channel 3 with the intake on and shoots at the far
 * end. The leave step keeps both the repositioning and the crossing clear of the frame.
 */
public abstract class Channel3FlowerBlindAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel3;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.pickFromFlowerAudienceDirect);
		addStep(AutoStates.leaveAudience);
		addStep(AutoStates.blindCrossChannel3);
		addStep(AutoStates.shoot);
		addStep(AutoStates.parkAudienceDirect);
	}
}
