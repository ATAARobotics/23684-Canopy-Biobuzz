package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel1 route for the red alliance. Same route as BlueChannel1Auto, flipped across the field.
@Autonomous
public class RedChannel1Auto extends Channel1Auto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
