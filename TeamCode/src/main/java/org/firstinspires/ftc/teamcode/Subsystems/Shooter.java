package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.control.controller.PIDController;
import com.aaravlabs.control.controller.SimpleMotorFeedforward;
import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Shooter flywheel.
 *
 * <p>Callers request a spin-up speed on {@code shooter/requestedRPM}, or enable {@code
 * shooter/autoTarget} to have the speed derived from the turret range. Either way, {@code
 * shooter/targetRPM} is the single published topic for the controller's current target: what the
 * PID/feedforward are actually chasing this tick.
 */
@Configurable
public class Shooter extends Node {
	private final SafeDevice<DcMotorEx> shooter;
	public static double kP = 0.0006, kI = 0.0, kD = 0.0;
	public static double kV = 0.00017569, kS = 0.0512, kA = 0.00018207;
	PIDController shooterPID;
	SimpleMotorFeedforward shooterFF;
	// The controller's current target: the requested RPM, or the range-derived auto RPM while
	// autoTarget is on. Read it via getTargetRPM() or the shooter/targetRPM topic.
	private volatile double targetRPM = 0.0;
	private volatile double currentRPM = 0.0;
	public static double STOP_POWER = 0.0;
	public static int MIN_RPM = 80;
	public static int RPM_TOLERANCE = 50;
	// Instantaneous: the wheel is at target RPM right now. Published on shooter/atRPM;
	// this is what auto's shoot window waits on.
	public boolean atRPM;

	// Latched for the duration of one spin-up request: set once the wheel first reaches
	// target RPM, cleared when the request ends. Published on shooter/isRPMEnough;
	// TeleOp's gate/elevator auto-feed use it so they stay engaged while the wheel dips
	// under load.
	public boolean isRPMEnough;

	private final String inputPrefix;
	private final boolean refreshControllers;
	public static double TICKS_PER_REVOLUTION = 28.0;
	public static final double RPM_CONVERSION = 60.0 / TICKS_PER_REVOLUTION;
	// Default spin-up speed a caller can request on shooter/requestedRPM.
	public static double DEFAULT_REQUESTED_RPM = 3100.0;

	// Range-derived auto target: slope/intercept per centimetre of turret range, clamped.
	private static final double AUTO_RPM_PER_CM = 5.07334;
	private static final double AUTO_RPM_INTERCEPT = 2613.15213;
	private static final double AUTO_RPM_MIN = 3000.0;
	private static final double AUTO_RPM_MAX = 4500.0;

	public Shooter(Orchestrator orchestrator, SafeDevice<DcMotorEx> shooter, String inputPrefix) {
		this(orchestrator, shooter, inputPrefix, false);
	}

	public Shooter(
			Orchestrator orchestrator, SafeDevice<DcMotorEx> shooter, String inputPrefix, boolean refreshControllers) {
		super(orchestrator);
		this.shooter = shooter;
		this.inputPrefix = inputPrefix;
		this.refreshControllers = refreshControllers;
		shooterFF = new SimpleMotorFeedforward(kS, kV, kA);
		shooterPID = new PIDController(kP, kI, kD);
		shooter.labels("write/shooter").run(m -> m.setDirection(DcMotor.Direction.REVERSE));
		orchestrator.getOrCreateTopic("shooter/currentRPM", Double.class);
		orchestrator.getOrCreateTopic("shooter/requestedRPM", Double.class);
		orchestrator.getOrCreateTopic("shooter/targetRPM", Double.class);
		orchestrator.getOrCreateTopic("shooter/atRPM", Boolean.class);
		orchestrator.getOrCreateTopic("shooter/isRPMEnough", Boolean.class);
		orchestrator.getOrCreateTopic("shooter/autoTarget", Boolean.class);
		orchestrator.publish("shooter/requestedRPM", 0.0);
		orchestrator.publish("shooter/targetRPM", 0.0);
	}

	@RunPeriodically(hz = 50, hardware = true)
	public void update() {
		if (refreshControllers) {
			refreshController();
		}

		targetRPM = orchestrator.getLatestValue("shooter/autoTarget", Boolean.class).orElse(false)
				? autoTargetRPM(
						orchestrator.getLatestValue("turret/Range", Double.class).orElse(0.0))
				: orchestrator.getLatestValue("shooter/requestedRPM", Double.class).orElse(0.0);
		currentRPM = shooter.raw().getVelocity() * RPM_CONVERSION; // rotations per minute
		// "At speed" is at or above the tolerance band, not just inside it: the wheel
		// overshoots on the way up and can still be above target when the setpoint drops.
		atRPM = (targetRPM > MIN_RPM) && (currentRPM >= targetRPM - RPM_TOLERANCE);

		// Latch "has reached RPM" for TeleOp (see the isRPMEnough field): set on first
		// reaching target, cleared when the spin-up request ends so the next request
		// starts fresh. Auto does not read this; it waits on the instantaneous atRPM.
		if (atRPM) {
			isRPMEnough = true;
		} else if (targetRPM <= MIN_RPM) {
			isRPMEnough = false;
		}

		if (targetRPM < MIN_RPM) {
			isRPMEnough = false;
		}

		// Same pattern as the Turret: this 50 Hz control loop runs on the hardware
		// thread, so it must not hand the write back to the gate executor, which would
		// put an unknown gap between the velocity read and the write. It checks the
		// restriction inline and writes the motor raw instead.
		boolean held = orchestrator.hardware().isRestricted("write");
		if (targetRPM > MIN_RPM) {
			double pidOutput = shooterPID.calculate(currentRPM, targetRPM);
			double ffOutput = shooterFF.calculate(targetRPM);
			if (!held) {
				shooter.raw().setPower(pidOutput + ffOutput);
			}
		} else {
			if (!held) {
				shooter.raw().setPower(STOP_POWER);
			}
			shooterPID.reset();
		}

		orchestrator.publish("shooter/currentRPM", currentRPM);
		orchestrator.publish("shooter/targetRPM", targetRPM);
		orchestrator.publish("shooter/atRPM", atRPM);
		orchestrator.publish("shooter/isRPMEnough", isRPMEnough);
	}

	/** Range-derived auto target RPM, clamped to the auto band. */
	static double autoTargetRPM(double rangeCm) {
		return Math.clamp(AUTO_RPM_PER_CM * rangeCm + AUTO_RPM_INTERCEPT, AUTO_RPM_MIN, AUTO_RPM_MAX);
	}

	/** The controller's current target RPM: the requested RPM, or the auto RPM while autoTarget is on. */
	public double getTargetRPM() {
		return targetRPM;
	}

	private void refreshController() {
		shooterPID.setPID(kP, kI, kD);
		shooterFF.setKs(kS);
		shooterFF.setKv(kV);
		shooterFF.setKa(kA);
	}

	@SubscribedTo(topic = "g2/right_trigger_pressed/rising")
	public void g2RightBumperRising() {
		if ("g2".equals(inputPrefix)) {
			orchestrator.publish("shooter/autoTarget", true);
		}
	}

	@SubscribedTo(topic = "g2/right_trigger_pressed/falling")
	public void g2RightBumperFalling() {
		if ("g2".equals(inputPrefix)) {
			orchestrator.publish("shooter/autoTarget", false);
			targetRPM = 0;
		}
	}
}
