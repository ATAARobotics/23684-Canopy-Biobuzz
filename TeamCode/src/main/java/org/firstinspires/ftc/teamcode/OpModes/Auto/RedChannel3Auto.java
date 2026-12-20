package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel3 route for the red alliance. Same route as BlueChannel3Auto, flipped across the field.
@Autonomous
public class RedChannel3Auto extends Channel3Auto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
