package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel2ScoringFlower route for the red alliance. Same route as BlueChannel2ScoringFlowerAuto, flipped across the field.
@Autonomous
public class RedChannel2ScoringFlowerAuto extends Channel2ScoringFlowerAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
