package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel3 route for the blue alliance. Same route as RedChannel3Auto, flipped across the field.
@Autonomous
public class BlueChannel3Auto extends Channel3Auto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
