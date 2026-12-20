package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2 route for the red alliance. Same route as BlueChannel2Auto, flipped across the field.
@Autonomous
public class RedChannel2Auto extends Channel2Auto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
