package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.safepedropathing.api.Paths;

import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.Arrays;

public class GoToShootOnScoring extends Submachine {
        public  GoToShootOnScoring(
                AutoContext ctx,
                FlowerChopper flowerChopper,
                Intake intake,
                Gate gate,
                ShooterKicker shooterKicker,
                Elevator elevator) {
            super(
                    "Go To Scoring",
                    Arrays.asList(
                            new FollowPathState(
                                    ctx,
                                    "ToScoringFlowerState",
                                    FollowPathState.EndStrategy.NOT_FOLLOWING,
                                    start ->
                                            Paths.curve(start, ctx.poses().firstFlowerControl1, ctx.poses().scoringFlowerIntake1)
                                            .linear(start, ctx.poses().scoringFlowerIntake1)),
                            new ShootingSub(ctx, gate, shooterKicker, intake, elevator,flowerChopper, true),
                            new FollowPathState(
                                    ctx,
                                    "LeaveScoringFlowerState",
                                    FollowPathState.EndStrategy.NOT_FOLLOWING,
                                    start -> Paths.line(start, ctx.poses().scoringFlowerLeave)
                                            .constant(Math.toRadians(90))),
                            new FlowerChoperUpState(ctx, flowerChopper)));
        }
}
