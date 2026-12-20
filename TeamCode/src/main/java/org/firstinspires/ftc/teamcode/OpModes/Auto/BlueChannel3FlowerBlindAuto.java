package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// Channel3FlowerBlind route for the blue alliance. Same route as RedChannel3FlowerBlindAuto, flipped across the field.
@Autonomous
public class BlueChannel3FlowerBlindAuto extends Channel3FlowerBlindAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
