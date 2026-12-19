package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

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
			Elevator elevator,
			boolean shooting) {
		super("Garden", steps(ctx, gate, shooterKicker, intake, elevator, shooting));
	}

	private static List<State> steps(
			AutoContext ctx,
			Gate gate,
			ShooterKicker shooterKicker,
			Intake intake,
			Elevator elevator,
			boolean shooting) {
		List<State> garden = new ArrayList<>();
		garden.add(new FollowPathState(
				ctx,
				"GotoGarden",
				FollowPathState.EndStrategy.SETTLED,
				start -> Paths.line(start, ctx.poses().toGarden).linear(start, ctx.poses().toGarden)));
		if (shooting) {
			garden.add(new ShootWindowSub(ctx, gate, shooterKicker));
		}
		garden.add(new InstantState("RunIntake", () -> intake.setPowerOverride(1.0)));
		garden.add(new InstantState("RunTransfer", () -> elevator.setPowerOverride(1.0)));
		garden.add(new FollowPathState(
				ctx,
				"CollectGarden",
				FollowPathState.EndStrategy.SETTLED,
				start -> Paths.line(start, ctx.poses().pickupGarden).constant(start)));
		garden.add(new WaitState("SettleCollect", 0.2));
		// Clear rather than latch 0.0: a latched override wins over the Elevator's auto-feed, so a
		// shoot window after the garden would open the gate with the elevator held at zero.
		garden.add(new InstantState("StopTransfer", () -> elevator.clearPowerOverride()));
		// Clear the override so TeleOp owns the intake again, and zero the stick topic once so a
		// held stick does not immediately re-intake.
		garden.add(new InstantState("StopIntake", () -> {
			intake.clearPowerOverride();
			ctx.orchestrator().publish("g2/left_stick_y", 0.0f);
		}));
		return garden;
	}
}
