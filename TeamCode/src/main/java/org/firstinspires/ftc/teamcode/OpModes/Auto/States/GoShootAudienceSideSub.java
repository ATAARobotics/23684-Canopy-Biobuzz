package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Parallel;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

public class GoShootAudienceSideSub extends Submachine {
	public GoShootAudienceSideSub(
			AutoContext ctx, FlowerChopper flowerChopper, Gate gate, ShooterKicker shooterKicker) {
		super(
				"Go To Audience",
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
														start -> Paths.line(start, ctx.poses().audienceshoot)
																.constant(start)),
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
														.constant(Math.toRadians(90)))),
						new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION))));
	}
}
