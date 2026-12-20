package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// SoloScoring route for the red alliance. Same route as BlueSoloScoringAuto, flipped across the field.
@Autonomous
public class RedSoloScoringAuto extends SoloScoringAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
