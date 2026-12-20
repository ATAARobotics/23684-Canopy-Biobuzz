package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2ScoringPark route for the red alliance. Same route as BlueChannel2ScoringParkAuto, flipped across the field.
@Autonomous
public class RedChannel2ScoringParkAuto extends Channel2ScoringParkAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
