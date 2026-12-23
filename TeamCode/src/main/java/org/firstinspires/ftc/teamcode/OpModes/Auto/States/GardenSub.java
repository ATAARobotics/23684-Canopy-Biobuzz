package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.safepedropathing.api.Paths;
import com.aaravlabs.safepedropathing.paths.interpolator.Interpolator;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * The garden route, in standardized feed phases (see {@link FeedCoordinator}): drop the
 * chopper as soon as the approach starts and purge the intake out at -0.3 on the way in, so
 * nectar stuck in the intake path clears before collecting, then collect at full power and
 * run one shoot window if asked. Each phase is a {@code HoldWhile} around its leg, so the
 * powers end with the leg that asked for them.
 */
public final class GardenSub extends Submachine {

	public GardenSub(
			AutoContext ctx, Gate gate, ShooterKicker shooterKicker, FlowerChopper flowerChopper, boolean shooting) {
		super("Garden", steps(ctx, gate, shooterKicker, flowerChopper, shooting));
	}

	private static List<State> steps(
			AutoContext ctx, Gate gate, ShooterKicker shooterKicker, FlowerChopper flowerChopper, boolean shooting) {
		List<State> garden = new ArrayList<>();

		State gotoGarden = ctx.follower().pose().y() < FieldMap.MIDLINE
				? new FollowPathState(
						ctx,
						"GotoGarden",
						FollowPathState.EndStrategy.SETTLED,
						start -> Paths.line(start, ctx.poses().toGarden).linear(start, ctx.poses().toGarden))
				: new FollowPathState(
						ctx,
						"GotoGarden",
						FollowPathState.EndStrategy.SETTLED,
						start -> Paths.through(
								start,
								ctx.poses().scoringToGardenThrough1,
								ctx.poses().scoringToGardenThrough2,
								ctx.poses().ScoringToGardenThrough3,
								ctx.poses().ScoringToGardenThrough4,
								ctx.poses().toGarden)
								.heading(Interpolator.piecewise()
										.until(0.6, Interpolator.constant(start))
										.until(
												1,
												Interpolator.linear(
														ctx.poses().scoringToGardenSegment2Start,
														ctx.poses().scoringToGardenSegment2End))));
		garden.add(new InstantState("ChopperDown", () -> flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION)));
		garden.add(ctx.feed().hold(FeedCoordinator.Phase.PURGE_TO_INTAKE, gotoGarden));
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
												.constant(start)
												.with(Constants.foresightConfig.maxPathSpeed.at(0.3))),
								new WaitState("SettleCollect", 0.2))));
		if (shooting) {
			garden.add(new ShootWindowSub(ctx, gate, shooterKicker));
		}
		// Zero the stick topic once so a held stick does not immediately re-intake in TeleOp.
		garden.add(new InstantState("ZeroLeftStick", () -> ctx.orchestrator().publish("g2/left_stick_y", 0.0f)));
		garden.add(new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION)));
		return garden;
	}
}
