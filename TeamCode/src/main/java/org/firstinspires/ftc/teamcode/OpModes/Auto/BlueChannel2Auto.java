package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel 2 route for the blue alliance. Same route as RedChannel2Auto, flipped across the field.
@Autonomous
public class BlueChannel2Auto extends Channel2Auto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
