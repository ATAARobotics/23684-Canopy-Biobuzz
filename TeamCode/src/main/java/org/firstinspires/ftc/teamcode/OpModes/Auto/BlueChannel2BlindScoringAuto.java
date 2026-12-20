package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2BlindScoring route for the blue alliance. Same route as RedChannel2BlindScoringAuto, flipped across the field.
@Autonomous
public class BlueChannel2BlindScoringAuto extends Channel2BlindScoringAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
