package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.Utils.Team;

@Autonomous
public class RedThreeTipAllianceAuto extends ThreeTipAllianceAuto {

    @Override
    protected Team getTeam() {
        return Team.RED;
    }
}
