package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Utils.Team;

@Autonomous
public class RedScoringSideThreeTipWithAlliance extends ScoringSideThreeTipWithAlliance{
    @Override
    protected Team getTeam() {
        return Team.RED;
    }
}
