package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;
import com.aaravlabs.safepedropathing.math.Pose;
import java.util.Arrays;

/**
 * Drive to {@code target} with the feed at full intake power the whole way, for
 * pollen that fell on the floor along the lane (under a tipped HIVE, across the centre line).
 * Nothing is aimed at and nothing is staged: whatever the intake scoops up on the way is what
 * the following shoot step fires. The caller appends the shoot, so this sub is drive-only.
 *
 * <p>Heading is constant at the target's: a linear heading would sweep the body's diagonal
 * across the HIVE bars mid-crossing, while the fixed heading keeps the body axis-aligned in
 * the lane (and the turret does the aiming at the shoot that follows anyway).
 */
public final class BlindCrossSub extends Submachine {

	public BlindCrossSub(AutoContext ctx, Pose target, Pose control) {
		super(
				"Blind Intake Cross",
				Arrays.asList(ctx.feed()
						.hold(
								FeedCoordinator.Phase.AT_INTAKE,
								new FollowPathState(
										ctx,
										"BlindCrossState",
										FollowPathState.EndStrategy.NOT_FOLLOWING,
										start -> control == null
												? Paths.line(start, target).constant(target.heading())
												: Paths.curve(start, control, target).constant(target.heading())))));
	}

	public BlindCrossSub(AutoContext ctx, Pose target) {
		this(ctx, target, null);
	}
}
