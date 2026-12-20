package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Solo route with the garden shot enabled (the step SoloAuto leaves commented out): shoot the
 * preload, shoot once from the garden then collect it, then audience flower, scoring shot,
 * scoring flower, and park scoring.
 */
public abstract class SoloGardenAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startSolo;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.goToGardenShooting);
		addStep(AutoStates.pickFromFlowerAudience);
		addStep(AutoStates.goToShootScoring);
		addStep(AutoStates.pickFromFlowerScoring);
		addStep(AutoStates.parkScoring);
	}
}
