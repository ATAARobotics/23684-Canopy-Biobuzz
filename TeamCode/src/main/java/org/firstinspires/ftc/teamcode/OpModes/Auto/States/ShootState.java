package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * Spins the shooter up with auto-targeting on, holds the gate open and the kicker feeding while
 * it settles. This state only owns spin-up: it is one branch of {@link ShootWindowSub}'s parallel
 * window, so it deliberately does not release the gate, kicker, or target when it ends -- the
 * window's teardown step does that once every branch is done. Releasing here would close the
 * gate mid-feed while the window's other branch is still running.
 */
public final class ShootState extends AbstractState {

	// How long the wheel must sit at RPM before spin-up counts as settled.
	private static final long SETTLE_NANOS = 250_000_000L;
	private static final double SHOOT_TIMEOUT_SECONDS = 4.0;

	private final AutoContext ctx;
	private final Gate gate;
	private final ShooterKicker shooterKicker;
	private final String stateName;

	private boolean settled;
	private long settledAtNanos;

	public ShootState(AutoContext ctx, Gate gate, ShooterKicker shooterKicker, String stateName) {
		this.ctx = ctx;
		this.gate = gate;
		this.shooterKicker = shooterKicker;
		this.stateName = stateName;
	}

	@Override
	public void init() {
		settled = false;
		settledAtNanos = 0L;
		startTimer(SHOOT_TIMEOUT_SECONDS);
		// Hold the gate open and the kicker at a fixed power so pollen reaches the wheel on spin-up.
		gate.setPowerOverride(true);
		shooterKicker.setPowerOverride(1.0);
		ctx.orchestrator().publish("shooter/autoTarget", true);
		setEndCondition(
				() -> timer().hasElapsed() || (settled && timer().elapsedNanos() - settledAtNanos >= SETTLE_NANOS));
	}

	@Override
	public void loop() {
		gate.setPowerOverride(true);
		Boolean atRpm = ctx.orchestrator()
				.getLatestValue("shooter/atRPM", Boolean.class)
				.orElse(false);
		if (!settled && Boolean.TRUE.equals(atRpm)) {
			settled = true;
			settledAtNanos = timer().elapsedNanos();
		}
		ctx.telemetry().addData("SevroOpen", gate.isOpen());
		ctx.telemetry()
				.addData(
						stateName,
						"target %.0f   current %.0f   atRPM %s   settled %s",
						ctx.orchestrator()
								.getLatestValue("shooter/targetRPM", Double.class)
								.orElse(0.0),
						ctx.orchestrator()
								.getLatestValue("shooter/currentRPM", Double.class)
								.orElse(0.0),
						atRpm,
						settled);
	}

	@Override
	public String name() {
		return stateName;
	}
}
