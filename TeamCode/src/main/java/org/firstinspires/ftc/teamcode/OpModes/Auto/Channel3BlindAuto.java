package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 3 blind route: shoot the preload, then cross the whole field down channel 3 with the
 * intake on the whole way (straight through the centre line, under the HIVEs, where pollen falls
 * when a HIVE tips), shoot whatever was scooped up at the far end, and park audience.
 */
public abstract class Channel3BlindAuto extends MainAuto {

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
		addStep(AutoStates.parkAudienceDirect);
	}
}
