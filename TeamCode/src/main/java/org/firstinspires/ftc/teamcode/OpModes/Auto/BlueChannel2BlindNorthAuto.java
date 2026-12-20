package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2BlindNorth route for the blue alliance. Same route as RedChannel2BlindNorthAuto, flipped across the field.
@Autonomous
public class BlueChannel2BlindNorthAuto extends Channel2BlindNorthAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
