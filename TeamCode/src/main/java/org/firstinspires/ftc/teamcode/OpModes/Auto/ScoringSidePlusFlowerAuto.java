package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

public abstract class ScoringSidePlusFlowerAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startScoringIntakeBack;
	}

	@Override
	public void setRoute() {
		addStep(AutoStates.waitForTip);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.leaveScoring);
		addStep(AutoStates.pickFromFlowerScoring);
		addStep(AutoStates.parkScoring);
		addStep("PartnerPark", 5);
	}
}
