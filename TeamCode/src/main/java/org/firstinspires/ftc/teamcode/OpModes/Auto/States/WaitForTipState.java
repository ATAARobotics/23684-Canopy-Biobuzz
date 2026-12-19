package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;
import java.util.Optional;
import org.firstinspires.ftc.teamcode.Subsystems.TipDetection;
import org.firstinspires.ftc.teamcode.Subsystems.TipDetection.TipDirection;

/**
 * Waits for {@link TipDetection} to publish a tip on {@link TipDetection#DIRECTION_TOPIC}, giving up
 * after {@code TIMEOUT_SECONDS} if none is confirmed. Once either happens, holds for an extra
 * {@code SETTLE_MS} before ending so the next step does not start the instant the wait resolves. An
 * empty latest value on the topic means no tip has been confirmed yet, so the wait runs to the timeout.
 */
public final class WaitForTipState extends AbstractState {

	private static final double TIMEOUT_SECONDS = 18.0;
	private static final long SETTLE_MS = 250;

	private final AutoContext ctx;

	private boolean triggered;
	private boolean timedOut;
	private long startNanos;
	private long triggeredNanos;
	private TipDirection direction = TipDirection.UNKNOWN;

	public WaitForTipState(AutoContext ctx) {
		this.ctx = ctx;
	}

	@Override
	public void init() {
		triggered = false;
		timedOut = false;
		direction = TipDirection.UNKNOWN;
		startNanos = System.nanoTime();
		triggeredNanos = 0L;
		// Start the give-up bound here so a route built during Driver-Station INIT doesn't burn it.
		startTimer(TIMEOUT_SECONDS);
		setEndCondition(() -> triggered && elapsedMs(triggeredNanos) >= SETTLE_MS);
	}

	@Override
	public void loop() {
		if (!triggered) {
			Optional<TipDirection> latest =
					ctx.orchestrator().getLatestValue(TipDetection.DIRECTION_TOPIC, TipDirection.class);
			if (latest.isPresent() && latest.get() != TipDirection.UNKNOWN) {
				direction = latest.get();
				trigger();
			} else if (timer().hasElapsed()) {
				timedOut = true;
				trigger();
			}
		}
		ctx.telemetry()
				.addData(
						"WaitForTip",
						"tip %s   triggered %s   settle %.0f/%.0fms   waited %.1f/%.0fs",
						direction,
						triggered
								? (timedOut ? "timeout" : "tip")
								: "waiting",
						triggered
								? elapsedMs(triggeredNanos)
								: 0.0,
						(double) SETTLE_MS,
						elapsedMs(startNanos) / 1000.0,
						TIMEOUT_SECONDS);
	}

	@Override
	public String name() {
		return "WaitForTipState";
	}

	private void trigger() {
		triggered = true;
		triggeredNanos = System.nanoTime();
	}

	private static double elapsedMs(long sinceNanos) {
		return (System.nanoTime() - sinceNanos) / 1_000_000.0;
	}
}
