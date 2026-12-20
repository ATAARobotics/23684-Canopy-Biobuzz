package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel3BlindGarden route for the blue alliance. Same route as RedChannel3BlindGardenAuto, flipped across the field.
@Autonomous
public class BlueChannel3BlindGardenAuto extends Channel3BlindGardenAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
