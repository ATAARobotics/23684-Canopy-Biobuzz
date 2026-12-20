package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Solo route from the scoring side (the mirror of SoloAuto): shoot the preload, leave to the
 * scoring flower leave pose (the proven entry to that sub), collect+shoot at the scoring flower,
 * transit to the west-lane point north of the frame (instead of cutting its north-west corner),
 * collect the audience flower, shoot from its leave pose, and park audience direct.
 */
public abstract class SoloScoringAuto extends MainAuto {

	@Override
	protected Pose getStartingPose() {
		return poses.startScoringIntakeBack;
	}

	@Override
	public void setRoute() {
		addStep("Settle", 2);
		addStep(AutoStates.shootPreload);
		addStep(AutoStates.leaveScoring);
		addStep(AutoStates.pickFromFlowerScoring);
		addStep(AutoStates.transitWestLaneNorth);
		addStep(AutoStates.pickFromFlowerAudienceDirect);
		addStep(AutoStates.shoot);
		addStep(AutoStates.parkAudienceDirect);
	}
}
