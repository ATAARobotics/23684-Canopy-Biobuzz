package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2BlindReturn route for the red alliance. Same route as BlueChannel2BlindReturnAuto, flipped across the field.
@Autonomous
public class RedChannel2BlindReturnAuto extends Channel2BlindReturnAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
