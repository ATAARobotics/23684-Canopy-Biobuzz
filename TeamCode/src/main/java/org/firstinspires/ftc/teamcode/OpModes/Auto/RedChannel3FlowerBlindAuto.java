package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel3FlowerBlind route for the red alliance. Same route as BlueChannel3FlowerBlindAuto, flipped across the field.
@Autonomous
public class RedChannel3FlowerBlindAuto extends Channel3FlowerBlindAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
