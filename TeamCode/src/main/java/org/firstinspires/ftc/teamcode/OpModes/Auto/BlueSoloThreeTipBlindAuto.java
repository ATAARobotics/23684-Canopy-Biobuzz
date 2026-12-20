package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// SoloThreeTipBlind route for the blue alliance. Same route as RedSoloThreeTipBlindAuto, flipped across the field.
@Autonomous
public class BlueSoloThreeTipBlindAuto extends SoloThreeTipBlindAuto {

	@Override
	protected Team getTeam() {
		return Team.BLUE;
	}
}
