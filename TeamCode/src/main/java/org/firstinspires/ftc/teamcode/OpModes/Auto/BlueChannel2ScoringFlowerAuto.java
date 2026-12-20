package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2ScoringFlower route for the blue alliance. Same route as RedChannel2ScoringFlowerAuto, flipped across the field.
@Autonomous
public class BlueChannel2ScoringFlowerAuto extends Channel2ScoringFlowerAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
