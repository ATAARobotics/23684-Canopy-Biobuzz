package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.HoldWhile;
import com.aaravlabs.autonomy.State;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;

/**
 * Owns the intake and elevator powers for autonomous, as one standardized set of phases
 * instead of each route latching overrides by hand.
 *
 * <p>Each drive leg is tagged with a {@link Phase} and wrapped in a {@link HoldWhile} (see
 * {@link #hold(Phase, State...)}), so a phase's powers apply on the leg's first loop and end
 * exactly when the leg ends -- normally, early, or on abort. Releasing a phase never leaves
 * the previous phase's powers latched into the next state: both motors drop to idle on every
 * release. The elevator demand from driving away from an intake is remembered in software
 * (not latched on the motor) as a floor, so a shoot approach that follows immediately keeps
 * the higher of the two powers instead of dropping to the shoot staging power.
 *
 * <p>Shooting is deliberately not a phase here: {@link ShootWindowSub} sequences spin-up,
 * gate-open, and the feed ({@link #feed(boolean)}) explicitly, so the gate opens before the
 * elevator ever feeds.
 */
public final class FeedCoordinator {

	/** What the robot is doing with the feed train; one phase per drive leg (or shoot step). */
	public enum Phase {
		/** Driving to an intake: pre-run both motors so the path is clear on arrival. */
		TO_INTAKE,
		/** Driving to an intake with the intake reversed: purge nectar stuck in the intake path
		 * out of the front on the way in, so collecting never jams against it. The elevator keeps
		 * its TO_INTAKE pre-run. */
		PURGE_TO_INTAKE,
		/** At the intake (collecting, wiggling): full power on both. */
		AT_INTAKE,
		/** Driving away from an intake: keep clearing, gently. Only on the leave leg. */
		FROM_INTAKE,
		/** Driving to a shot, and staging at the shot pose: keep the intake turning gently
		 * (as it did all through the old shoot window) and feed toward the closed gate. */
		TO_SHOOT,
		/** Anything else (parking, transit): both motors off, remembered floor cleared. */
		IDLE
	}

	// Standardized powers per phase. TO_INTAKE pre-runs below AT_INTAKE's full power so balls
	// seat themselves on arrival instead of jamming against a stopped transfer.
	private static final double TO_INTAKE_INTAKE = 0.9;
	private static final double TO_INTAKE_ELEVATOR = 0.6;
	private static final double PURGE_TO_INTAKE_INTAKE = -0.3;
	private static final double AT_INTAKE_POWER = 1.0;
	private static final double FROM_INTAKE_INTAKE = 0.3;
	private static final double FROM_INTAKE_ELEVATOR = 0.6;
	private static final double TO_SHOOT_INTAKE = 0.6;
	private static final double TO_SHOOT_ELEVATOR = 0.4;
	private static final double FEED_ELEVATOR = 1.0;

	private final Intake intake;
	private final Elevator elevator;

	// Elevator power demanded by driving away from an intake, remembered across the release
	// of that leg so an immediately following shoot approach keeps the higher power. Cleared
	// by any intake approach, by idling, and by feeding.
	private double elevatorFloor = 0.0;

	public FeedCoordinator(Intake intake, Elevator elevator) {
		this.intake = intake;
		this.elevator = elevator;
	}

	/**
	 * Wraps {@code legs} in a {@link HoldWhile} applying {@code phase} for exactly their
	 * duration: the phase's powers land before the legs' first loop and its release runs
	 * after their stop, on every exit path.
	 */
	public HoldWhile hold(Phase phase, State... legs) {
		return new HoldWhile(phase.name(), on -> setPhase(phase, on), legs);
	}

	/**
	 * Applies ({@code on}) or releases ({@code on} false) a phase. Every release drops both
	 * motors to idle -- on abort too -- so no phase's power can leak into whatever state
	 * follows. {@link Phase#FROM_INTAKE} and {@link Phase#TO_SHOOT} releases differ only in
	 * software: they keep the remembered elevator floor, so an immediately following shoot
	 * approach (or the shot's own staging) recomputes the higher power when it applies;
	 * nothing stays latched on the motor in between.
	 */
	public void setPhase(Phase phase, boolean on) {
		if (!on) {
			switch (phase) {
				case FROM_INTAKE:
				case TO_SHOOT:
					// Motors off; elevatorFloor survives in software only (see above).


					set(0.0, 0.0);
					break;
				default:
					setIdle();
					break;
			}
			return;
		}
		switch (phase) {
			case TO_INTAKE:
				elevatorFloor = 0.0;
				set(TO_INTAKE_INTAKE, TO_INTAKE_ELEVATOR);
				break;
			case PURGE_TO_INTAKE:
				elevatorFloor = 0.0;
				set(PURGE_TO_INTAKE_INTAKE, TO_INTAKE_ELEVATOR);
				break;
			case AT_INTAKE:
				elevatorFloor = 0.0;
				set(AT_INTAKE_POWER, AT_INTAKE_POWER);
				break;
			case FROM_INTAKE:
				elevatorFloor = FROM_INTAKE_ELEVATOR;
				set(FROM_INTAKE_INTAKE, FROM_INTAKE_ELEVATOR);
				break;
			case TO_SHOOT:
				set(TO_SHOOT_INTAKE, shootElevator());
				break;
			case IDLE:
			default:
				setIdle();
				break;
		}
	}

	/**
	 * The shoot itself, once the gate is open: full elevator. Released back to the shoot
	 * staging power; {@link #idle()} at teardown clears everything.
	 */
	public void feed(boolean on) {
		set(TO_SHOOT_INTAKE, on ? FEED_ELEVATOR : shootElevator());
	}

	/** Both motors off and the remembered elevator floor cleared. */
	public void idle() {
		setIdle();
	}

	// The higher of the shoot staging power and whatever driving away from an intake left
	// behind, so heading to a shot straight after collecting keeps clearing at the depart rate.
	private double shootElevator() {
		return Math.max(TO_SHOOT_ELEVATOR, elevatorFloor);
	}

	private void setIdle() {
		elevatorFloor = 0.0;
		set(0.0, 0.0);
	}

	private void set(double intakePower, double elevatorPower) {
		intake.setPowerOverride(intakePower);
		elevator.setPowerOverride(elevatorPower);
	}
}
