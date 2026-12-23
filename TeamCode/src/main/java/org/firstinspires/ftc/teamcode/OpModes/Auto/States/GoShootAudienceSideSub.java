package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Parallel;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;

import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

import java.util.Arrays;

public class GoShootAudienceSideSub extends Submachine {
    public GoShootAudienceSideSub(
            AutoContext ctx,
            FlowerChopper flowerChopper,
            Intake intake,
            Gate gate,
            ShooterKicker shooterKicker,
            Elevator elevator) {
        super(
                "Go To Audience",
                Arrays.asList(
                        new Parallel("ToScoringFlowerState",
                                new FollowPathState(
                                        ctx,
                                        "ToScoringFlowerState",
                                        FollowPathState.EndStrategy.NOT_FOLLOWING,
                                        start -> Paths.line(start,ctx.poses().audienceshoot)
                                                .constant(start)),
                                new InstantState(()->{
                                    if(ctx.follower().completion() > 0.5)
                                        ctx.orchestrator().publish("shooter/autoTarget", false);
                                })
                        ),
                        new ShootingSub(ctx, gate, shooterKicker, intake, elevator, flowerChopper, true),
                        new FollowPathState(
                                ctx,
                                "LeaveScoringFlowerState",
                                FollowPathState.EndStrategy.NOT_FOLLOWING,
                                start -> Paths.line(start, ctx.poses().scoringFlowerLeave)
                                        .constant(Math.toRadians(90))),
                        new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION))));
    }
}
