package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Submachine;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * A full shoot of whatever is staged: close the chopper, run one shoot window, stop the intake.
 * Feeding during the window is the Elevator's auto-feed; this sub never overrides the elevator.
 *
 * <p>{@code flowerShooting} is kept from staging's API (its 1.0 s vs 0.2 s post-spin waits);
 * both paths now dwell from spin-up-ready, and the uniform window covers staging's effective
 * flower timing (settle plus its 1.0 s wait).
 */
public final class ShootingSub extends Submachine {

	private static final double FEED_WINDOW_SECONDS = 2.0;

	public ShootingSub(
			AutoContext ctx,
			Gate gate,
			ShooterKicker shooterKicker,
			Intake intake,
			FlowerChopper flowerChopper,
			boolean flowerShooting) {
		super(
				"Shooter",
				Arrays.asList(
						new InstantState(
								"ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION)),
						new ShootWindowSub(ctx, gate, shooterKicker, FEED_WINDOW_SECONDS),
						new InstantState("StopIntake", () -> intake.setPowerOverride(0.0))));
	}
}
