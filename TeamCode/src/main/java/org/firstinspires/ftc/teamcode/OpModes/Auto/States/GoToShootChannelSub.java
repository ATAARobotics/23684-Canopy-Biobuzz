package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;
import com.aaravlabs.safepedropathing.math.Pose;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * Drive to a channel shoot pose and shoot. With no control pose the drive is a straight line
 * down the lane (channels 1 and 2 pass on the red side of the HIVE frame); with one, it curves through
 * that pose first (channel 3 approaches from the red lane, then turns toward blue on the scoring
 * side of the frame, so the path never crosses the frame). No leave step: the next state routes from the
 * shoot pose itself, so leaving toward a flower would only add travel.
 */
public final class GoToShootChannelSub extends Submachine {

	public GoToShootChannelSub(
			AutoContext ctx,
			FlowerChopper flowerChopper,
			Gate gate,
			ShooterKicker shooterKicker,
			Pose shootPose,
			Pose control) {
		super(
				"Go To Channel Shoot",
				Arrays.asList(
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.TO_SHOOT,
										new FollowPathState(
												ctx,
												"ToChannelShootState",
												FollowPathState.EndStrategy.NOT_FOLLOWING,
												start -> control == null
														? Paths.line(start, shootPose).linear(start, shootPose)
														: Paths.curve(start, control, shootPose)
																.linear(start, shootPose))),
						new ShootingSub(ctx, gate, shooterKicker, flowerChopper)));
	}
}
