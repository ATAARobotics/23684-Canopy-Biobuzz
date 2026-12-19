package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * Drive to the channel 2 shoot pose and shoot. No leave step: the next state routes from the
 * shoot pose itself, so leaving toward the scoring flower would only add travel.
 */
public final class GoToShootChannel2Sub extends Submachine {

	public GoToShootChannel2Sub(
			AutoContext ctx,
			FlowerChopper flowerChopper,
			Intake intake,
			Gate gate,
			ShooterKicker shooterKicker) {
		super(
				"Go To Channel 2 Shoot",
				Arrays.asList(
						new FollowPathState(
								ctx,
								"ToChannel2ShootState",
								FollowPathState.EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().channel2Shoot).linear(start, ctx.poses().channel2Shoot)),
						new ShootingSub(ctx, gate, shooterKicker, intake, flowerChopper, true)));
	}
}
