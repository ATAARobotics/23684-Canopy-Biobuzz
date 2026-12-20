package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2GardenFirst route for the red alliance. Same route as BlueChannel2GardenFirstAuto, flipped across the field.
@Autonomous
public class RedChannel2GardenFirstAuto extends Channel2GardenFirstAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
