package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;

import org.firstinspires.ftc.teamcode.Subsystems.Elevator;

/**
 * Holds the shoot window open until the shooter reports it is at RPM <em>and</em> has stayed there
 * for the settle dwell, then ends. The dwell is tracked with the state's own {@code timer()} --
 * started at construction-free entry, checked against a named constant -- so a wheel that flickers
 * in and out of the RPM band resets the dwell instead of tripping the shot early.
 *
 * <p>Bounded by the 4 s give-up timer started here: if the wheel never reaches RPM (a dead topic
 * will do it), the window ends anyway and the routine drives on, rather than freezing.
 */
public final class WaitForShotState extends AbstractState {

	// How long the wheel must sit at RPM before the shot counts as ready.
	private static final long SETTLE_NANOS = 250_000_000L;
	private static final double SHOOT_TIMEOUT_SECONDS = 2.0;

	private final AutoContext ctx;
	private final String stateName;

	private boolean settled;
	private long settledAtNanos;

	public WaitForShotState(AutoContext ctx, String stateName) {
		this.ctx = ctx;
		this.stateName = stateName;
	}

	@Override
	public void init() {
		settled = false;
		settledAtNanos = 0L;
		startTimer(SHOOT_TIMEOUT_SECONDS);
		setEndCondition(
				() -> timer().hasElapsed() || (settled && timer().elapsedNanos() - settledAtNanos >= SETTLE_NANOS));
	}

	@Override
	public void loop() {
		Boolean atRpm = ctx.orchestrator()
				.getLatestValue("shooter/atRPM", Boolean.class)
				.orElse(false);
		if (!settled && Boolean.TRUE.equals(atRpm)) {
			settled = true;
			settledAtNanos = timer().elapsedNanos();
		} else if (settled && !Boolean.TRUE.equals(atRpm)) {
			settled = false;
		}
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
