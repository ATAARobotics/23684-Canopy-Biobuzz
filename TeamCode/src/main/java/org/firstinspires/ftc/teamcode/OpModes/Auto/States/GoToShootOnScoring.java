package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Parallel;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * Drive to the scoring-side shooting pose (staging the elevator on the way, at the higher of
 * the shoot power and any just-left intake), run one shoot window, then leave with the feed
 * idle and close the chopper.
 */
public final class GoToShootOnScoring extends Submachine {

	public GoToShootOnScoring(AutoContext ctx, FlowerChopper flowerChopper, Gate gate, ShooterKicker shooterKicker) {
		super(
				"Go To Scoring",
				Arrays.asList(
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.TO_SHOOT,
										new Parallel(
												"ToScoringFlowerState",
												new FollowPathState(
														ctx,
														"ToScoringFlowerState",
														FollowPathState.EndStrategy.NOT_FOLLOWING,
														start -> Paths.curve(
																start,
																ctx.poses().firstFlowerControl1,
																ctx.poses().scoringFlowerIntake1)
																.linear(start, ctx.poses().scoringFlowerIntake1)),
												new InstantState(() -> {
													if (ctx.follower().completion() > 0.5) ctx.orchestrator().publish("shooter/autoTarget", false);
												}))),
						new ShootingSub(ctx, gate, shooterKicker, flowerChopper),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.IDLE,
										new FollowPathState(
												ctx,
												"LeaveScoringFlowerState",
												FollowPathState.EndStrategy.NOT_FOLLOWING,
												start -> Paths.line(start, ctx.poses().scoringFlowerLeave)
														.constant(ctx.poses().scoringFlowerLeave.heading()))),
						new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION))));
	}
}
