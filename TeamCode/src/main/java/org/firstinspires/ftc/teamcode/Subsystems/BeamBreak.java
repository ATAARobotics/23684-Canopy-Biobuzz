package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.TouchSensor;

/**
 * Direction-aware pollen counter built on the beam-break sensor under the intake.
 *
 * <p>The beam break is a digital {@link TouchSensor}: {@link TouchSensor#isPressed()} is {@code true}
 * while the beam is broken, i.e. a pollen is sitting at the intake. A single beam cannot tell which
 * way a pollen is moving, so direction is inferred from the intake and elevator power (published on
 * {@code intake/power} and {@code elevator/power}) at the moment a beam edge completes.
 *
 * <h3>Counting model</h3>
 * {@code count} is the number of pollen currently inside the robot. Only <em>edges</em> change it, so
 * a pollen that jams in the beam (intake and elevator opposing) leaves the beam continuously broken
 * and is never double counted.
 *
 * <table>
 *   <caption>Edge classification</caption>
 *   <tr><th>Edge</th><th>Context</th><th>Meaning</th><th>&Delta; count</th></tr>
 *   <tr><td>clear&harr;broken</td><td>intake in</td><td>pollen entered from outside</td><td>+1</td></tr>
 *   <tr><td>clear&harr;broken</td><td>elevator out</td><td>pollen fell back from elevator (already counted)</td><td>0</td></tr>
 *   <tr><td>broken&harr;clear</td><td>intake in</td><td>pollen moved up into elevator (still inside)</td><td>0</td></tr>
 *   <tr><td>broken&harr;clear</td><td>elevator out</td><td>pollen pushed out the mouth</td><td>-1</td></tr>
 *   <tr><td>any</td><td>opposed/idle</td><td>ambiguous (jam forming or settling)</td><td>0</td></tr>
 * </table>
 */
@Configurable
public class BeamBreak extends Node {

	/** Intake power above this counts as driving pollen inward (intaking). */
	public static double INTAKE_IN_THRESHOLD = 0.1;

	/** Elevator power below this (negative) counts as driving pollen outward toward the mouth. */
	public static double ELEVATOR_OUT_THRESHOLD = -0.1;

	/**
	 * How long (milliseconds) the raw beam state must stay unchanged before a change is trusted, so a
	 * chattering beam does not register as several pollen. This must be shorter than the beam-break
	 * time of the fastest pollen you want to count, or the pulse clears before it is committed.
	 * 10 ms is about one control cycle at the 100 Hz poll rate; raise it if the beam chatters.
	 */
	public static double DEBOUNCE_MILLIS = 10.0;

	private enum Direction {
		INWARD,
		OUTWARD,
		AMBIGUOUS
	}

	private final SafeDevice<TouchSensor> beam;

	// Written by the power callbacks, which Synapse dispatches on separate threads; read by the
	// hardware-thread poll. Each is a single field read, so volatile is enough.
	private volatile double intakePower = 0.0;
	private volatile double elevatorPower = 0.0;

	// Debounce + edge state, only touched from the hardware-thread poll.
	private boolean lastRaw;
	private long candidateSinceNanos;
	private boolean broken;
	private boolean primed;
	private int count;

	public BeamBreak(Orchestrator orchestrator, SafeDevice<TouchSensor> beam) {
		super(orchestrator);
		this.beam = beam;

		// Intake and Elevator publish these; create them here so subscribing before either node has
		// ticked is harmless.
		orchestrator.getOrCreateTopic("intake/power", Double.class);
		orchestrator.getOrCreateTopic("elevator/power", Double.class);
		orchestrator.getOrCreateTopic("beam/count", Integer.class);
		orchestrator.getOrCreateTopic("beam/broken", Boolean.class);
		orchestrator.getOrCreateTopic("beam/direction", String.class);
	}

	@SubscribedTo(topic = "intake/power")
	public void onIntakePower(Double power) {
		intakePower = power != null ? power : 0.0;
	}

	@SubscribedTo(topic = "elevator/power")
	public void onElevatorPower(Double power) {
		elevatorPower = power != null ? power : 0.0;
	}

	@RunPeriodically(hz = 100, hardware = true)
	public void poll() {
		boolean raw = beam.raw().isPressed();
		long now = System.nanoTime();

		// The first read establishes the starting state without counting, so pollen already sitting
		// in the beam at init is not mistaken for a fresh intake.
		if (!primed) {
			lastRaw = raw;
			broken = raw;
			candidateSinceNanos = now;
			primed = true;
			publish();
			return;
		}

		if (raw != lastRaw) {
			// Raw state flipped: (re)start the stability window for the new value.
			lastRaw = raw;
			candidateSinceNanos = now;
		} else if (raw != broken && now - candidateSinceNanos >= debounceNanos()) {
			// The new state has held steady for DEBOUNCE_MILLIS: commit it as an edge.
			broken = raw;
			onEdge(broken);
		}

		publish();
	}

	private static long debounceNanos() {
		return (long) (DEBOUNCE_MILLIS * 1_000_000.0);
	}

	/** Applies a single debounced beam edge to the count based on the current motor context. */
	private void onEdge(boolean nowBroken) {
		Direction direction = currentDirection();
		if (nowBroken) {
			// clear -> broken: only a pollen arriving from outside is a new one.
			if (direction == Direction.INWARD) {
				count++;
			}
		} else {
			// broken -> clear: only a pollen leaving through the mouth leaves the robot.
			if (direction == Direction.OUTWARD) {
				count--;
			}
		}
		if (count < 0) {
			count = 0;
		}
	}

	/**
	 * Classifies which way pollen is being driven right now. When intake and elevator oppose (both
	 * driving, or neither) the result is {@link Direction#AMBIGUOUS}: pollen is jammed in the beam and
	 * no edge should complete, but if one does it is not counted.
	 */
	private Direction currentDirection() {
		boolean intakeIn = intakePower > INTAKE_IN_THRESHOLD;
		boolean elevatorOut = elevatorPower < ELEVATOR_OUT_THRESHOLD;
		if (intakeIn && !elevatorOut) {
			return Direction.INWARD;
		}
		if (elevatorOut && !intakeIn) {
			return Direction.OUTWARD;
		}
		return Direction.AMBIGUOUS;
	}

	private void publish() {
		orchestrator.publish("beam/count", count);
		orchestrator.publish("beam/broken", broken);
		orchestrator.publish("beam/direction", currentDirection().name());
	}

	/** Number of pollen currently inside the robot. */
	public int getCount() {
		return count;
	}

	/** Whether the beam is currently broken (a pollen is at the intake). */
	public boolean isBroken() {
		return broken;
	}

	/** Current inferred pollen travel direction, for telemetry. */
	public String directionName() {
		return currentDirection().name();
	}

	@Override
	public void close() {
		// Read-only sensor; nothing to release.
	}
}
