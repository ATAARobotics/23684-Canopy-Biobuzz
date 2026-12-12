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
	public static double kV = 0.000175, kS = 0.08, kA = 0.0;
	PIDController shooterPID;
	SimpleMotorFeedforward shooterFF;
	// The controller's current target: the requested RPM, or the range-derived auto RPM while
	// autoTarget is on. Read it via getTargetRPM() or the shooter/targetRPM topic.
	private volatile double targetRPM = 0.0;
	private volatile double currentRPM = 0.0;
	public static double STOP_POWER = 0.0;
	public static int MIN_RPM = 80;
	public static int RPM_TOLERANCE = 250;
	public boolean atRPM;

	public boolean eightyPercent;
	private final String inputPrefix;
	private final boolean refreshControllers;
	public static double TICKS_PER_REVOLUTION = 28.0;
	public static final double RPM_CONVERSION = 60.0 / TICKS_PER_REVOLUTION;
	// Default spin-up speed a caller requests on shooter/requestedRPM (e.g. ShootState in auto).
	public static double DEFAULT_REQUESTED_RPM = 3100.0;

	// Range-derived auto target: slope/intercept per centimetre of turret range, clamped.
	private static final double AUTO_RPM_PER_CM = 3.13403;
	private static final double AUTO_RPM_INTERCEPT = 2821.406683100;
	private static final double AUTO_RPM_MIN = 3100.0;
	private static final double AUTO_RPM_MAX = 3400.0;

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
		orchestrator.getOrCreateTopic("shooter/eightyPercent", Boolean.class);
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
		atRPM = (targetRPM > MIN_RPM) && (currentRPM >= targetRPM -  RPM_TOLERANCE);
		eightyPercent = (targetRPM > MIN_RPM) && (currentRPM >= (targetRPM * 0.8) - RPM_TOLERANCE);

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
		orchestrator.publish("shooter/eightyPercent", eightyPercent);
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
