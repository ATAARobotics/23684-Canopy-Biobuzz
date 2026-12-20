package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel3ScoringPark route for the blue alliance. Same route as RedChannel3ScoringParkAuto, flipped across the field.
@Autonomous
public class BlueChannel3ScoringParkAuto extends Channel3ScoringParkAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
