package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel 2 route for the red alliance.
@Autonomous
public class RedChannel2Auto extends Channel2Auto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
