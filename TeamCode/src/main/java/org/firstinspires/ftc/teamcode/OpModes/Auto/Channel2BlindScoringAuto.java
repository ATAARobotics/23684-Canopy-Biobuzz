package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 2 blind-to-scoring route: shoot the preload, cross toward scoring (Y>70.5) down channel 2
 * with the intake on the whole way (pollen that fell on the red side of the HIVE), shoot at the
 * scoring end of channel 2, collect the
 * garden, shoot from channel 2 again, and park audience.
 */
public abstract class Channel2BlindScoringAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startChannel2;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.blindCrossChannel2);
		addStep(AutoStates.shoot);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToShootChannel2);
		addStep(AutoStates.parkAudienceDirect);
	}
}
