package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2BlindScoring route for the red alliance. Same route as BlueChannel2BlindScoringAuto, flipped across the field.
@Autonomous
public class RedChannel2BlindScoringAuto extends Channel2BlindScoringAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
