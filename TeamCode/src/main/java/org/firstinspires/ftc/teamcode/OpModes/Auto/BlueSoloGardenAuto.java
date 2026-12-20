package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// SoloGarden route for the blue alliance. Same route as RedSoloGardenAuto, flipped across the field.
@Autonomous
public class BlueSoloGardenAuto extends SoloGardenAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
