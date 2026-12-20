package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel3Blind route for the red alliance. Same route as BlueChannel3BlindAuto, flipped across the field.
@Autonomous
public class RedChannel3BlindAuto extends Channel3BlindAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
