package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;
import com.aaravlabs.autonomy.HoldWhile;
import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * One shot, as one explicit sequence -- the order is the runner's, not two subsystems racing
 * topics:
 *
 * <ol>
 *   <li>spin up (kicker on, auto-target on) with the elevator at its shoot staging power and
 *       the gate still closed, so pollen queues at the gate instead of entering a slow wheel;
 *   <li>wait until the wheel has held at RPM continuously for the settle dwell;
 *   <li>open the gate -- always first;
 *   <li>confirm the gate is open, then let the servo travel;
 *   <li>only then feed: elevator at feed power for the feed dwell.
 * </ol>
 *
 * <p>There is deliberately no step that feeds before the gate opens, and no step that opens
 * the gate after feeding has started: if the wheel never settles at RPM, or the gate never
 * reports open, the remaining steps are skipped and the window tears down having shot nothing,
 * rather than feeding a closed gate or a slow wheel. The waits record whether they actually
 * succeeded (a timeout is not a success), and later steps check that record.
 *
 * <p>Teardown is fire-and-forget: close the gate, hold the kicker at zero while the wheel
 * coasts (clearing its override would hand it back to RPM logic, which keeps kicking above
 * 400 RPM), drop the target, and idle the feed. The wheel coasts down on its own; the
 * routine drives on.
 */
public final class ShootWindowSub extends Submachine {

	// How long the wheel must sit at RPM before the gate opens.
	private static final double AT_RPM_SETTLE_SECONDS = 0.25;

	// Give up waiting for the wheel (or the gate) rather than freeze the routine.
	private static final double SHOOT_TIMEOUT_SECONDS = 2.0;
	private static final double GATE_TIMEOUT_SECONDS = 1.0;

	// Time for the gate servo to physically travel after the open command, before feeding.
	private static final double GATE_SETTLE_SECONDS = 0.1;

	// Minimum dwell with the gate open and the elevator feeding, before teardown. Field
	// testing (Channel 1 auto) showed 0.4 s truncates the shot: only three preload pieces
	// left before teardown, and pollen queued in the elevator from a flower intake never
	// reached the wheel in time, so that shot fired nothing.
	private static final double FEED_DWELL_SECONDS = 0.8;

	public ShootWindowSub(AutoContext ctx, Gate gate, ShooterKicker shooterKicker) {
		super("ShootWindow", steps(ctx, gate, shooterKicker));
	}

	private static List<State> steps(AutoContext ctx, Gate gate, ShooterKicker shooterKicker) {
		// Wait on the latched isRPMEnough, not the instantaneous atRPM: at speed the wheel
		// oscillates around the target, so the instantaneous signal (within 50 RPM of target)
		// drops in and out and a continuous-settle wait never accumulates -- it times out, the
		// feed below is skipped, and nothing shoots, even though the Gate (which listens to
		// the same latched signal) has already opened. The latch is per spin-up request (Shooter
		// clears it when the target drops), so within one shoot window it cannot be stale.
		StableWait atRpmWait = new StableWait(
				ctx,
				"WaitAtRpmSettled",
				() -> Boolean.TRUE.equals(
						ctx.orchestrator()
								.getLatestValue("shooter/isRPMEnough", Boolean.class)
								.orElse(false)),
				AT_RPM_SETTLE_SECONDS,
				SHOOT_TIMEOUT_SECONDS,
				() -> true,
				true);
		// TODO: "gate/open" is published when Gate.open() is commanded, not from servo position
		// feedback, so this wait (plus the settle delay after it) only confirms the command and
		// the topic, not that the servo physically moved. Revisit if the gate gains feedback.
		StableWait gateWait = new StableWait(
				ctx,
				"WaitGateOpen",
				() -> Boolean.TRUE.equals(
						ctx.orchestrator()
								.getLatestValue("gate/open", Boolean.class)
								.orElse(false)),
				0.0,
				GATE_TIMEOUT_SECONDS,
				() -> atRpmWait.succeeded,
				false);
		return Arrays.asList(
				new InstantState("SpinUp", () -> {
					ctx.feed().setPhase(FeedCoordinator.Phase.TO_SHOOT, true);
					shooterKicker.setPowerOverride(1.0);
					ctx.orchestrator().publish("shooter/autoTarget", true);
				}),
				atRpmWait,
				new InstantState("GateOpen", () -> {
					if (atRpmWait.succeeded) {
						gate.setPowerOverride(true);
					}
				}),
				gateWait,
				new WaitState("GateSettle", GATE_SETTLE_SECONDS),
				new HoldWhile("Feed", on -> {
					if (atRpmWait.succeeded && gateWait.succeeded) {
						ctx.feed().feed(on);
					} else if (on) {
						// Shot aborted by a timeout: don't keep staging pollen at a
						// closed gate; teardown idles the feed again right after.
						ctx.feed().idle();
					}
				}, new WaitState("FeedDwell", FEED_DWELL_SECONDS)),
				new InstantState("ShooterStop", () -> {
					gate.setPowerOverride(false);
					shooterKicker.setPowerOverride(0.0);
					ctx.orchestrator().publish("shooter/autoTarget", false);
					ctx.orchestrator().publish("shooter/requestedRPM", 0.0);
					ctx.feed().idle();
				}));
	}

	/**
	 * Waits until {@code condition} has held continuously for {@code stableSeconds}, or the
	 * timeout elapses. {@link #succeeded} records which happened -- the sequence checks it, so a
	 * timeout ends the wait without being mistaken for success. If {@code enabled} is false when
	 * the wait is entered, it ends immediately with {@code succeeded} false, so a later wait whose
	 * predecessor already failed doesn't burn its own timeout.
	 */
	private static final class StableWait extends AbstractState {

		private final AutoContext ctx;
		private final String stateName;
		private final BooleanSupplier condition;
		private final long stableNanos;
		private final double timeoutSeconds;
		private final BooleanSupplier enabled;
		private final boolean showShooterTelemetry;

		private boolean active;
		private boolean succeeded;
		private boolean tracking;
		private long stableSinceNanos;

		StableWait(
				AutoContext ctx,
				String stateName,
				BooleanSupplier condition,
				double stableSeconds,
				double timeoutSeconds,
				BooleanSupplier enabled,
				boolean showShooterTelemetry) {
			this.ctx = ctx;
			this.stateName = stateName;
			this.condition = condition;
			this.stableNanos = (long) (stableSeconds * 1_000_000_000.0);
			this.timeoutSeconds = timeoutSeconds;
			this.enabled = enabled;
			this.showShooterTelemetry = showShooterTelemetry;
		}

		@Override
		public void init() {
			active = enabled.getAsBoolean();
			succeeded = false;
			tracking = false;
			stableSinceNanos = 0L;
			startTimer(timeoutSeconds);
			setEndCondition(() -> !active || succeeded || timer().hasElapsed());
		}

		@Override
		public void loop() {
			if (showShooterTelemetry) {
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
										.getLatestValue("shooter/isRPMEnough", Boolean.class)
										.orElse(false));
			}
			if (!active || !condition.getAsBoolean()) {
				tracking = false;
				return;
			}
			long now = timer().elapsedNanos();
			if (!tracking) {
				tracking = true;
				stableSinceNanos = now;
			}
			if (now - stableSinceNanos >= stableNanos) {
				succeeded = true;
			}
		}

		@Override
		public String name() {
			return stateName;
		}
	}
}
