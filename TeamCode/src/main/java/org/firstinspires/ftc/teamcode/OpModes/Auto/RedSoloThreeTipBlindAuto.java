package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

// SoloThreeTipBlind route for the red alliance. Same route as BlueSoloThreeTipBlindAuto, flipped across the field.
@Autonomous
public class RedSoloThreeTipBlindAuto extends SoloThreeTipBlindAuto {

	@Override
	protected Team getTeam() {
		return Team.RED;
	}
}
