package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.Arrays;

/**
 * The solo three-tip blind sweep: transit (feed idle) to {@code sweepStart} on the centre
 * line, then intake blindly toward the red wall at {@code sweepEnd}, facing the wall the whole
 * sweep, for pollen that fell along the centre line. The next state routes from the wall pose.
 */
public final class BlindWallSweepSub extends Submachine {

	public BlindWallSweepSub(AutoContext ctx) {
		super(
				"Blind Wall Sweep",
				Arrays.asList(
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.IDLE,
										new FollowPathState(
												ctx,
												"ToSweepStartState",
												FollowPathState.EndStrategy.NOT_FOLLOWING,
												start -> Paths.line(start, ctx.poses().sweepStart)
														.linear(start, ctx.poses().sweepStart))),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.AT_INTAKE,
										new FollowPathState(
												ctx,
												"WallSweepState",
												FollowPathState.EndStrategy.NOT_FOLLOWING,
												start -> Paths.line(start, ctx.poses().sweepEnd)
														.constant(ctx.poses().sweepEnd.heading())))));
	}
}
