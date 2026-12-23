package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Parallel;
import com.aaravlabs.autonomy.Submachine;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * One shoot window: spin the wheel up while the feed window runs, then tear down without waiting
 * for the wheel to spin down -- with this much momentum that takes seconds the routine does not
 * have, and nothing downstream needs the wheel stopped, only not feeding.
 *
 * <p>Feeding itself is subsystem-owned during the window: the gate override holds the gate open
 * and the Elevator auto-feeds at {@code gate/open && shooter/atRPM}, so pollen moves exactly
 * while the wheel is at speed. The window ends when both branches are done -- spin-up settled
 * <em>and</em> the feed branch's at-RPM wait plus dwell elapsed ({@link FeedWindowSub}) -- so a
 * slow spin-up extends feeding instead of truncating it. Elevator override is never touched here;
 * in the flower route it is already latched on by the caller and switched off by the caller after
 * this sub.
 *
 * <p>Teardown is fire-and-forget: close the gate, hold the kicker at zero while the wheel coasts
 * (clearing its override would hand it back to RPM logic, which keeps kicking above 400 RPM), and
 * drop the target. The wheel coasts down on its own; the routine drives on.
 */
public final class ShootWindowSub extends Submachine {

	public ShootWindowSub(AutoContext ctx, Gate gate, Elevator elevator, ShooterKicker shooterKicker) {
		super(
				"ShootWindow",
				Arrays.asList(
						new Parallel(
								"Shoot",
								new ShootState(ctx, gate, shooterKicker, "SpinUp"),
								new FeedWindowSub(ctx, elevator)),
						new InstantState("ShooterStop", () -> {
							gate.setPowerOverride(false);
							shooterKicker.setPowerOverride(0.0);
							ctx.orchestrator().publish("shooter/autoTarget", false);
							ctx.orchestrator().publish("shooter/requestedRPM", 0.0);
						})));
	}
}
