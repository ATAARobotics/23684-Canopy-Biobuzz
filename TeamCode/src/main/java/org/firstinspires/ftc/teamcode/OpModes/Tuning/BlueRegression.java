package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.aaravlabs.safepedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Regression data collection for the blue alliance. Same starting pose as BlueTeleOp; all tuning
// and recording behavior lives in MainRegression.
@TeleOp(name = "Blue Regression", group = "TeleOp")
public class BlueRegression extends MainRegression {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}

	@Override
	protected Pose getStartingPose() {
		// Mirrored from the red start pose, same as BlueTeleOp.
		return new Pose(FieldMap.mirror(61.69), 6.45, Math.PI / 2.0);
	}
}
