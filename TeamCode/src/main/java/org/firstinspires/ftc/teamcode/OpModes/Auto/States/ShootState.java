package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * Commands spin-up: holds the gate open, kicks at a fixed power, and enables auto-target, then
 * ends after one loop. It is one branch of {@link ShootWindowSub}'s parallel window; the
 * window's duration is owned by the other branch ({@link FeedWindowSub}), never by this state --
 * ending this branch early is safe because the gate and kicker overrides are latched in the
 * subsystems, not released by this state. Releasing them here would close the gate mid-feed
 * while the window's other branch is still running; teardown belongs to the window's final step.
 *
 * <p>Waiting for the wheel to actually reach speed is {@link WaitForShotState}'s job (in the feed
 * branch); this state only issues the command.
 */
public final class ShootState extends AbstractState {

	private final AutoContext ctx;
	private final Gate gate;
	private final ShooterKicker shooterKicker;
	private final String stateName;

	public ShootState(AutoContext ctx, Gate gate, ShooterKicker shooterKicker, String stateName) {
		this.ctx = ctx;
		this.gate = gate;
		this.shooterKicker = shooterKicker;
		this.stateName = stateName;
	}

	@Override
	public void init() {
		// Hold the gate open and the kicker at a fixed power so pollen reaches the wheel on spin-up.
		// Auto runs the kicker at 0.5 so the slower feed still cycles all four balls through.
		gate.setPowerOverride(true);
		shooterKicker.setPowerOverride(0.5);
		ctx.orchestrator().publish("shooter/autoTarget", true);
		// End after one loop: the parallel window's other branch owns the window's duration.
		setEndCondition(() -> true);
	}

	@Override
	public void loop() {
		// Re-assert every loop, as staging did: the gate override write is queued, and
		// re-issuing keeps the commanded-open state pinned until teardown.
		gate.setPowerOverride(true);
		ctx.telemetry().addData("SevroOpen", gate.isOpen());
		ctx.telemetry()
				.addData(
						stateName,
						"target %.0f   current %.0f   atRPM %s",
						ctx.orchestrator()
								.getLatestValue("shooter/targetRPM", Double.class)
								.orElse(0.0),
						ctx.orchestrator()
								.getLatestValue("shooter/currentRPM", Double.class)
								.orElse(0.0),
						ctx.orchestrator()
								.getLatestValue("shooter/atRPM", Boolean.class)
								.orElse(false));
	}

	@Override
	public String name() {
		return stateName;
	}
}
