package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

/**
 * Channel 3 route: shoot the preload from the channel 3 start, collect the audience flower, shoot
 * from the top of channel 3 (approach curves through the west lane so it never crosses the HIVE
 * frame), transit to the west-lane point north of the frame so the garden leg does not cut the
 * frame's north-west corner, collect the garden, dogleg east to the audience flower leave pose
 * before the second channel 3 approach (so that curve does not graze the west flower), shoot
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
		addStep(AutoStates.transitWestLaneNorth);
		addStep(AutoStates.goToGarden);
		addStep(AutoStates.goToAudienceFlowerLeaveKeepHeading);
		addStep(AutoStates.goToShootChannel3);
		addStep(AutoStates.parkAudienceDirect);
	}
}
