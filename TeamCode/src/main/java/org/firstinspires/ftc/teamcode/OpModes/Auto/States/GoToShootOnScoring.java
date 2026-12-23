package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Parallel;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * Drive to the scoring-side shooting pose, run one shoot window, then leave and close the
 * chopper. The solo route's second shot: staging's sequence, with the shoot delegated to
 * {@link ShootingSub} and the chopper close as a named instant action.
 */
public final class GoToShootOnScoring extends Submachine {

	public GoToShootOnScoring(
			AutoContext ctx,
			FlowerChopper flowerChopper,
			Intake intake,
			Gate gate,
			ShooterKicker shooterKicker,
			Elevator elevator) {
		super(
				"Go To Scoring",
				Arrays.asList(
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
								})),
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
