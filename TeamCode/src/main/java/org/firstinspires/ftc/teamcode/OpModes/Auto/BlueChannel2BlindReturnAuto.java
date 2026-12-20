package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2BlindReturn route for the blue alliance. Same route as RedChannel2BlindReturnAuto, flipped across the field.
@Autonomous
public class BlueChannel2BlindReturnAuto extends Channel2BlindReturnAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
