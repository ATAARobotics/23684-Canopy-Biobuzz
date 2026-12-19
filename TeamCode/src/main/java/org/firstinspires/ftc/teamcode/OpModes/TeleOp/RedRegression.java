package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.aaravlabs.safepedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Regression data collection for the red alliance. Same starting pose as RedTeleOp; all tuning
// and recording behavior lives in MainRegression.
@TeleOp(name = "Red Regression", group = "TeleOp")
public class RedRegression extends MainRegression {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}

	@Override
	protected Pose getStartingPose() {
		// Same red audience-side start as RedTeleOp.
		return new Pose(61.69, 6.45, Math.PI / 2.0);
	}
}
