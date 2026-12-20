package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * The garden route, in standardized feed phases (see {@link FeedCoordinator}): drive to the
 * garden pre-running the intake (or staging the elevator, when it shoots from there), run one
 * shoot window if asked, then collect at full power. Each phase is a {@code HoldWhile}
 * around its leg, so the powers end with the leg that asked for them; the shoot window tears
 * itself down before the collect starts, so the coasting wheel never overlaps a drive with a
 * mechanism still commanded on.
 */
public final class GardenSub extends Submachine {

	public GardenSub(AutoContext ctx, Gate gate, ShooterKicker shooterKicker, boolean shooting) {
		super("Garden", steps(ctx, gate, shooterKicker, shooting));
	}

	private static List<State> steps(AutoContext ctx, Gate gate, ShooterKicker shooterKicker, boolean shooting) {
		List<State> garden = new ArrayList<>();
		garden.add(ctx.feed()
				.hold(
						shooting ? FeedCoordinator.Phase.TO_SHOOT : FeedCoordinator.Phase.TO_INTAKE,
						new FollowPathState(
								ctx,
								"GotoGarden",
								FollowPathState.EndStrategy.SETTLED,
								start -> Paths.line(start, ctx.poses().toGarden).linear(start, ctx.poses().toGarden))));
		if (shooting) {
			garden.add(new ShootWindowSub(ctx, gate, shooterKicker));
		}
		garden.add(ctx.feed()
				.hold(
						FeedCoordinator.Phase.AT_INTAKE,
						new Submachine(
								"CollectGarden",
								new FollowPathState(
										ctx,
										"CollectGardenDrive",
										FollowPathState.EndStrategy.SETTLED,
										start -> Paths.line(start, ctx.poses().pickupGarden)
												.constant(start)),
								new WaitState("SettleCollect", 0.2))));
		return garden;
	}
}
