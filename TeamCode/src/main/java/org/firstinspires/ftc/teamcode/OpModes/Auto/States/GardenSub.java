package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Parallel;
import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.safepedropathing.api.Paths;
import com.aaravlabs.safepedropathing.paths.interpolator.Interpolator;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * The garden route: drive to the garden, run one shoot window if asked, then hold intake and
 * transfer on for the collect drive and switch both off when the drive settles. The shoot window
 * tears itself down (gate closed, kicker held at zero, target dropped) before the collect drive
 * starts, so the wheel coasting down never overlaps the drive with a mechanism still commanded on.
 */
public final class GardenSub extends Submachine {

	public GardenSub(
			AutoContext ctx,
			Gate gate,
			ShooterKicker shooterKicker,
			Intake intake,
			FlowerChopper flowerChopper,
			Elevator elevator,
			boolean shooting) {
		super("Garden", steps(ctx, gate, shooterKicker, intake, flowerChopper, elevator, shooting));
	}

	private static List<State> steps(
			AutoContext ctx,
			Gate gate,
			ShooterKicker shooterKicker,
			Intake intake,
			FlowerChopper flowerChopper,
			Elevator elevator,
			boolean shooting) {
		List<State> garden = new ArrayList<>();

		if (ctx.follower().pose().y() < FieldMap.MIDLINE) {
			garden.add(new FollowPathState(
					ctx,
					"GotoGarden",
					FollowPathState.EndStrategy.SETTLED,
					start -> Paths.line(start, ctx.poses().toGarden).linear(start, ctx.poses().toGarden)));
		} else {
			garden.add(
					new Parallel("GotoGarden",
					new FollowPathState(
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
													ctx.poses().scoringToGardenSegment2End)))),
					new InstantState(()->{ if(ctx.follower().completion() > 0.6 && ctx.follower().completion() < 0.8) flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION);}))

			);
		}
		garden.add(new InstantState("RunIntake", () -> intake.setPowerOverride(1.0)));
		garden.add(new InstantState("RunTransfer", () -> elevator.setPowerOverride(1.0)));
		garden.add(new InstantState("ChopperDown", () -> flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION)));
		garden.add(new FollowPathState(
				ctx,
				"CollectGarden",
				FollowPathState.EndStrategy.SETTLED,
				start -> Paths.line(start, ctx.poses().pickupGarden)
						.constant(start)
						.with(Constants.foresightConfig.maxPathSpeed.at(0.3))));
		garden.add(new WaitState("SettleCollect", 0.2));
		garden.add(new InstantState("StopTransfer", () -> elevator.setPowerOverride(0.0)));
		if (shooting) {
			garden.add(new ShootWindowSub(ctx, gate, elevator, shooterKicker));
		}
		// Clear the override so TeleOp owns the intake again, and zero the stick topic once so a
		// held stick does not immediately re-intake.
		garden.add(new InstantState("StopIntake", () -> {
			intake.clearPowerOverride();
			ctx.orchestrator().publish("g2/left_stick_y", 0.0f);
		}));
		garden.add(new InstantState("ChopperDown", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION)));
		return garden;
	}
}
