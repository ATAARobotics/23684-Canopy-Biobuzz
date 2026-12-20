package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// SoloGarden route for the red alliance. Same route as BlueSoloGardenAuto, flipped across the field.
@Autonomous
public class RedSoloGardenAuto extends SoloGardenAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
