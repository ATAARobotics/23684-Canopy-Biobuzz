package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Parallel;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;

import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.Arrays;

public class AlliancePushPark extends Submachine {
    public AlliancePushPark(AutoContext ctx) {
        super(
                "Go To Audience",
                Arrays.asList(
                        new FollowPathState(
                                ctx,
                                "ToScoringPark",
                                FollowPathState.EndStrategy.NOT_FOLLOWING,
                                start -> Paths.line(start,ctx.poses().audiencePushPark1)
                                        .linear(start,ctx.poses().audiencePushPark1)),
                        new FollowPathState(
                                ctx,
                                "PushAlliance",
                                FollowPathState.EndStrategy.NOT_FOLLOWING,
                                start -> Paths.line(start, ctx.poses().audiencePark)
                                        .constant(Math.toRadians(270))
                                        .with(Constants.foresightConfig.maxPathSpeed.at(0.3)))));
    }
}
