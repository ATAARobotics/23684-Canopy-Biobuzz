package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Solo route plus the centre-line wall sweep: as SoloAuto, but between the audience flower and the
 * scoring shot, transit to (24.5, 70.5) facing the wall and intake blindly west into the wall at
 * X=6.5, picking up whatever fell along the centre line, then shoot scoring and take the scoring
 * flower before parking scoring.
 */
public abstract class SoloThreeTipBlindAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startSolo;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.pickFromFlowerAudience);
		addStep(AutoStates.blindWallSweep);
		addStep(AutoStates.goToShootScoring);
		addStep(AutoStates.pickFromFlowerScoring);
		addStep(AutoStates.parkScoring);
	}
}
