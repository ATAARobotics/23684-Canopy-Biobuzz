package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// SoloScoring route for the blue alliance. Same route as RedSoloScoringAuto, flipped across the field.
@Autonomous
public class BlueSoloScoringAuto extends SoloScoringAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
