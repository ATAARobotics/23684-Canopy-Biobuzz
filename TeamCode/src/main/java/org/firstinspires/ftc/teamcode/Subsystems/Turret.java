package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.control.controller.PIDController;
import com.aaravlabs.control.controller.ProfiledPIDController;
import com.aaravlabs.control.controller.SimpleMotorFeedforward;
import com.aaravlabs.control.trajectory.TrapezoidProfile;
import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.aaravlabs.synapse.ftc.SafeHardwareMap;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;

/**
 * Aims the turret at our alliance's HIVE cell from the cell's field position and the robot pose. A manual goal
 * overrides it. Angles grow clockwise from straight ahead.
 */

@Configurable
public class Turret extends Node {

	public static final String SOURCE_LOCALIZATION = "LOCALIZATION";
	public static final String SOURCE_MANUAL = "MANUAL";
	public static final String SOURCE_OFF = "OFF";

	// Topic published by the g1 reset (dpad) to clear the driver's manual aim offset.
	public static final String RESET_OFFSETS_TOPIC = "turret/resetOffsets";

	private static final double LOOP_PERIOD_SEC = 0.00833333333;
	private static final double MIN_PROFILE_CONSTRAINT = 1e-3;
	// Stop pushing once the turret is this close to a limit.
	private static final double LIMIT_EPS_DEG = 0.5;
	// How close to a limit the turret must be, in degrees, to count as "blocked" when the target sits
	// outside the travel range and cannot be reached.
	private static final double LIMIT_BLOCK_BAND_DEG = 3.0;
	// 25 ticks is 0.5 s at 50 Hz. The voltage read is the slow part.
	private static final int BATTERY_REFRESH_TICKS = 25;
	// Number of |error| samples behind the settle reading on the tuning screen.
	private static final int SETTLE_WINDOW_SAMPLES = 25;

	private final SafeDevice<CRServo> turretServo1;
	private final SafeDevice<CRServo> turretServo2;
	private final SafeDevice<DcMotorEx> encoderMotor;
	private final SafeHardwareMap safeMap;
	// Null on the tuner: the tuning OpMode has no odometry.
	private final Follower follower;
	// Gamepad that owns the aim offset: "g2".
	private final String inputPrefix;
	// Alliance this turret aims for: 'B' or 'R'. Comes from the running OpMode's Team (getTeam().allianceLetter()),
	// so BlueTeleOp aims at the blue cell instead of a stale config default.
	private final char allianceLetter;

	private final ProfiledPIDController profiledPid;

	private final PIDController pidController;
	private final SimpleMotorFeedforward feedforward;
	private double constraintsV = -1.0;
	private double constraintsA = -1.0;
	private double prevSetpointVel;

	// Driver-set during a run. Instance state, not Panels statics, which outlive a match.
	private volatile double aimOffsetDeg;

	// Bench override: face this absolute angle instead of a cell.
	private volatile Double manualGoal;

	// Zero is captured once per power session, not per OpMode, so it persists across the
	// auto -> teleop switch (each OpMode builds a new Turret). The intake encoder backing this
	// is not power-cycled between OpModes, so its count carries over; a power cycle resets both
	// the encoder and these statics together. Re-zeroing per OpMode would make the turret read
	// startAngleDeg at teleop init regardless of where auto left it, aiming off by however far
	// auto moved it.
	private static boolean zeroCaptured;
	private static int zeroTicks;

	// Whether the previous tick had a target. Re-acquiring one re-seeds the profile.
	private boolean hadTarget;

	private int batteryTick;
	private double batteryVoltage = TurretConfig.nominalVoltage;

	// Latched when the goal changes, so the tuning screen reports the cycle that just finished.
	private final SettleWindow settleWindow = new SettleWindow();
	private boolean goalInitialized;
	private double lastGoal;
	private double cyclePeakErrorDeg;
	private volatile double lastCyclePeakErrorDeg;
	private volatile double lastCycleSettleErrorDeg;

	// Loop state snapshots published for telemetry and read by the getters.
	private volatile double angleDeg;
	private volatile double aimDeg;
	private volatile double goalDeg;
	private volatile double errorDeg;
	private volatile double setpointDeg;
	private volatile double setpointVelDegPerSec;
	private volatile double ffVolts = 0;
	private volatile double pidVolts;
	private volatile double power;
	private volatile boolean atLimit;
	// True when the target sits outside the travel range and the turret is pinned against a limit.
	private volatile boolean blockedAtLimit;
	// Whether the current aim has a copy inside the travel range; refreshed each tick in track().
	private boolean goalReachable = true;
	private volatile int encoderTicks;
	private volatile String source = SOURCE_OFF;
	private volatile String targetName = "—";
	private volatile double dist;

	public Turret(
			Orchestrator orchestrator,
			SafeHardwareMap safeMap,
			SafeDevice<CRServo> turretServo1,
			SafeDevice<CRServo> turretServo2,
			SafeDevice<DcMotorEx> encoderMotor,
			Follower follower,
			String inputPrefix,
			char allianceLetter) {
		super(orchestrator);
		this.safeMap = safeMap;
		this.turretServo1 = turretServo1;
		this.turretServo2 = turretServo2;
		this.encoderMotor = encoderMotor;
		this.follower = follower;
		this.inputPrefix = inputPrefix;
		this.allianceLetter = allianceLetter;

		this.turretServo1.run(
				(s) -> s.setDirection(
						TurretConfig.servo1Reversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		this.turretServo2.run(
				(s) -> s.setDirection(
						TurretConfig.servo2Reversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		this.encoderMotor.run(
				(m) -> m.setDirection(
						TurretConfig.encoderReversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));

		this.profiledPid = new ProfiledPIDController(
				0.0,
				0.0,
				0.0,
				new TrapezoidProfile.Constraints(
						Math.max(TurretConfig.maxVelocityDegPerSec, MIN_PROFILE_CONSTRAINT),
						Math.max(TurretConfig.maxAccelerationDegPerSec2, MIN_PROFILE_CONSTRAINT)),
				LOOP_PERIOD_SEC);
		this.pidController = new PIDController(0, 0, 0);
		this.feedforward = new SimpleMotorFeedforward(0.0, 0.0, 0.0, LOOP_PERIOD_SEC);
	}

	@RunPeriodically(hz = 120, hardware = true)
	public void controlLoop() {
		double angle = measureAngle();

		Aim aim = computeAim();
		boolean hasTarget = aim != null;
		double goal = hasTarget ? track(angle, aim) : holdPosition(angle);
		hadTarget = hasTarget;
		if (hasTarget) {
			recordCycle(goal);
		}

		// 		TurretConfig.kp = TurretConfig.getKp(errorDeg);
		// 		TurretConfig.kd = TurretConfig.getKd(errorDeg);

		refreshBattery();
		double commandedVolts = ffVolts + pidVolts;

		atLimit = false;
		double power = hasTarget ? toPower(commandedVolts) : 0.0;

		// Test the commanded volts, not the servo power. toPower() applies TurretConfig.powerSign, so positive
		// volts raise the angle under either sign. The power sign only agrees with the volts when powerSign is
		// +1. Inverted, this check would cut the volts that back the turret off a limit, and it would latch at
		// the travel end.
		if (angle >= TurretConfig.maxAngleDeg - LIMIT_EPS_DEG && commandedVolts > 0.0) {
			power = 0.0;
			atLimit = true;
		} else if (angle <= TurretConfig.minAngleDeg + LIMIT_EPS_DEG && commandedVolts < 0.0) {
			power = 0.0;
			atLimit = true;
		}
		// Blocked: the driver wants an angle the mechanics cannot reach, and the turret is sitting at the
		// end of its travel trying to get there.
		blockedAtLimit = hasTarget
				&& !goalReachable
				&& (angle >= TurretConfig.maxAngleDeg - LIMIT_BLOCK_BAND_DEG
						|| angle <= TurretConfig.minAngleDeg + LIMIT_BLOCK_BAND_DEG);
		boolean held = orchestrator.hardware().isRestricted("write");

		if (!held) {
			turretServo1.raw().setPower(power);
			turretServo2.raw().setPower(power);
		}

		publish(angle, goal, aim, power);
	}

	// Encoder ticks since the zero taken on the first tick, in degrees, plus the configured start angle.
	// The first-tick zero is captured at the physical power-on position; startAngleDeg (0 = straight ahead)
	// shifts the reported angle so the turret can be started at, say, 90° and still read 90°.
	private double measureAngle() {
		int ticks = encoderMotor.raw().getCurrentPosition();
		if (!zeroCaptured) {
			zeroTicks = ticks;
			zeroCaptured = true;
		}
		encoderTicks = ticks - zeroTicks;
		return encoderTicks / TurretConfig.countsPerTurretDegree() + TurretConfig.startAngleDeg;
	}

	// Nothing to aim at: hold still and re-seed the profile. Without this, the next target would start
	// from a stale setpoint.
	private double holdPosition(double angle) {
		profiledPid.reset(angle);
		pidController.reset();
		prevSetpointVel = 0.0;
		ffVolts = 0.0;
		pidVolts = 0.0;
		setpointDeg = angle;
		setpointVelDegPerSec = 0.0;
		errorDeg = 0.0;
		return angle;
	}

	// Pick the goal inside the travel range, then advance the trapezoid profile and the PID by one tick.
	// Re-seed from the measurement on the first tick and whenever a target is re-acquired.
	private double track(double angle, Aim aim) {
		goalReachable = isReachable(aim.angleDeg);
		double goal = selectGoal(aim.angleDeg, angle);
		if (!goalInitialized || !hadTarget) {
			profiledPid.reset(angle);
			pidController.reset();
			prevSetpointVel = 0.0;
		}
		refreshController();
		profiledPid.setGoal(goal);
		// Advance the trapezoid profile one tick. profiledPid's own output is unused (pidController drives
		// the turret), but calculate() is what advances the internal setpoint that getSetpoint() reports and
		// that backs the feedforward. Without this the setpoint stays frozen at the reset angle.
		profiledPid.calculate(angle);
		pidVolts = pidController.calculate(angle, goal);
		TrapezoidProfile.State setpoint = profiledPid.getSetpoint();
		ffVolts = feedforward.calculate(prevSetpointVel, setpoint.velocity);
		prevSetpointVel = setpoint.velocity;
		setpointDeg = setpoint.position;
		setpointVelDegPerSec = setpoint.velocity;
		// The PID that actually drives the turret is pidController, not profiledPid, so report the real
		// position error against the goal rather than profiledPid's internal (unused) PID error.
		errorDeg = goal - angle;
		return goal;
	}

	private double toPower(double volts) {
		double power = volts / Math.max(batteryVoltage, 1e-6);
		return clamp(power, -1.0, 1.0);
	}

	private void refreshBattery() {
		batteryTick--;
		if (batteryTick <= 0) {
			batteryTick = BATTERY_REFRESH_TICKS;
			batteryVoltage = Math.abs(readBatteryVoltage());
		}
	}

	// Keep the peak and settle error of this cycle until the goal moves on.
	private void recordCycle(double goal) {
		double absError = Math.abs(errorDeg);
		if (absError > cyclePeakErrorDeg) {
			cyclePeakErrorDeg = absError;
		}
		settleWindow.add(absError);

		if (!goalInitialized) {
			lastGoal = goal;
			goalInitialized = true;
		} else if (Math.abs(goal - lastGoal) > 1e-6) {
			lastCyclePeakErrorDeg = cyclePeakErrorDeg;
			lastCycleSettleErrorDeg = settleWindow.mean();
			cyclePeakErrorDeg = 0.0;
			lastGoal = goal;
		}
	}

	private void publish(double angle, double goal, Aim aim, double servoPower) {
		boolean hasTarget = aim != null;

		source = hasTarget ? aim.source : SOURCE_OFF;
		targetName = hasTarget ? aim.targetName : "—";
		angleDeg = angle;
		aimDeg = hasTarget ? aim.angleDeg : angle;
		goalDeg = goal;
		power = servoPower;

		orchestrator.publish("turret/angle", angle);
		orchestrator.publish("turret/goal", goal);
		orchestrator.publish("turret/error", errorDeg);
		orchestrator.publish("turret/ffVolts", ffVolts);
		orchestrator.publish("turret/pidVolts", pidVolts);
		orchestrator.publish("turret/power", servoPower);
		orchestrator.publish("turret/source", source);
		orchestrator.publish("turret/targetName", targetName);
		orchestrator.publish("turret/offsetAimDeg", aimOffsetDeg);
		orchestrator.publish("turret/atLimit", atLimit);
		orchestrator.publish("turret/blockedAtLimit", blockedAtLimit);
		orchestrator.publish("turret/Range", dist);
	}

	// ── aiming ────────────────────────────────────────────────────────────────────

	/** What the turret should be facing this tick. */
	private static final class Aim {
		// Absolute turret angle in degrees clockwise from the robot's forward, the same frame as the measured
		// angle. Adding the current angle here would make the goal chase the turret.
		final double angleDeg;
		final String source;
		final String targetName;

		Aim(double angleDeg, String source, String targetName) {
			this.angleDeg = angleDeg;
			this.source = source;
			this.targetName = targetName;
		}
	}

	// Absolute turret angle to aim at, or null when there is nothing to aim at.
	private Aim computeAim() {
		Double manual = manualGoal;
		if (manual != null) {
			// The bench override is an absolute angle; only the aim offset applies.
			return new Aim(manual + aimOffsetDeg, SOURCE_MANUAL, String.format(Locale.US, "MANUAL(%.1f)", manual));
		}

		double[] cell = cellPosition();
		Pose pose = follower == null ? null : follower.pose();
		// Apply the turret pivot offset in the robot's local frame. The old code called pose.plus(...) and
		// threw the result away (and NPE'd when pose was null), so offsetX/offsetY were never applied.
		if (pose != null) {
			pose = pose.compose(new Pose(TurretConfig.offsetX, TurretConfig.offsetY, 0.0));
		}
		if (cell != null && pose != null) {
			double dx = cell[0] - pose.x();
			double dy = cell[1] - pose.y();
			// Pedro's heading grows counter-clockwise and ours clockwise, so heading − cell azimuth gives the
			// absolute turret angle. The current angle must not be added.
			double bearing = wrapDeg(Math.toDegrees(pose.heading() - Math.atan2(dy, dx)));
			double rangeCm = Math.hypot(dx, dy) * 2.54;
			dist = rangeCm;
			return new Aim(
					bearing + aimOffsetDeg,
					SOURCE_LOCALIZATION,
					String.format(Locale.US, "CELL(%.1f, %.1f)", cell[0], cell[1]));
		}
		return null;
	}

	// "SCORING" or "AUDIENCE" for the half of the field the robot is on, or null if unknown.
	private String fieldHalf() {
		if (follower == null) {
			return null;
		}
		Pose pose = follower.pose();
		if (pose == null) {
			return null;
		}
		return pose.y() > TurretConfig.halfSplitY ? "SCORING" : "AUDIENCE";
	}

	// Fixed field position of our HIVE cell, in PedroPathing inches, or null if unknown.
	private double[] cellPosition() {
		String half = fieldHalf();
		if (half == null) {
			return null;
		}
		boolean blue = allianceLetter == 'B';
		boolean scoring = "SCORING".equals(half);
		double x = blue ? FieldMap.mirror(TurretConfig.redAimX) : TurretConfig.redAimX;
		double y = scoring ? FieldMap.mirror(TurretConfig.redAimY) : TurretConfig.redAimY;
		return new double[] {x, y};
	}

	// Of the wanted angle and ± a whole turn, pick the copy inside the travel range closest to the current
	// angle, so a small correction is not sent the long way round. In the dead band of 360 − (max − min)
	// degrees (69° at the current limits), no copy fits. This clamps to the nearest end, so the turret gets
	// as close to the target as the mechanics allow.
	private static double selectGoal(double angleWanted, double currentAngle) {
		double min = TurretConfig.minAngleDeg;
		double max = TurretConfig.maxAngleDeg;
		double best = clamp(angleWanted, min, max);
		double bestDistance = Double.POSITIVE_INFINITY;
		for (int k = -1; k <= 1; k++) {
			double candidate = angleWanted + 360.0 * k;
			if (candidate < min || candidate > max) {
				continue;
			}
			double distance = Math.abs(candidate - currentAngle);
			if (distance < bestDistance) {
				bestDistance = distance;
				best = candidate;
			}
		}
		return best;
	}

	// True if the wanted angle, plus or minus whole turns, lands inside the travel range.
	private static boolean isReachable(double angleWanted) {
		double min = TurretConfig.minAngleDeg;
		double max = TurretConfig.maxAngleDeg;
		for (int k = -2; k <= 2; k++) {
			double candidate = angleWanted + 360.0 * k;
			if (candidate >= min && candidate <= max) {
				return true;
			}
		}
		return false;
	}

	// ── gamepad ───────────────────────────────────────────────────────────────────
	// Dpad left/right trims the aim angle by 1°, y zeroes the aim offset.

	@SubscribedTo(topic = "g2/dpad_left/rising")
	public void g2DpadLeft() {
		if ("g2".equals(inputPrefix)) {
			nudgeAim(-1.0);
		}
	}

	@SubscribedTo(topic = "g2/dpad_right/rising")
	public void g2DpadRight() {
		if ("g2".equals(inputPrefix)) {
			nudgeAim(1.0);
		}
	}

	@SubscribedTo(topic = "g2/y/rising")
	public void g2ZeroOffsets() {
		if ("g2".equals(inputPrefix)) {
			aimOffsetDeg = 0.0;
		}
	}

	/** Clears the manual aim correction. Fired when the robot resets to a field pose. */
	@SubscribedTo(topic = RESET_OFFSETS_TOPIC)
	public void resetOffsets() {
		aimOffsetDeg = 0.0;
	}

	// 1° per press.
	private void nudgeAim(double direction) {
		aimOffsetDeg += direction;
	}

	// ── helpers ───────────────────────────────────────────────────────────────────

	// Push the live Panels gains and limits into the controller so edits land immediately.
	private void refreshController() {
		profiledPid.setPID(nonNegative(TurretConfig.kp), nonNegative(TurretConfig.ki), nonNegative(TurretConfig.kd));
		profiledPid.setIZone(Math.max(TurretConfig.iZone, 0.0));
		profiledPid.setIntegratorRange(TurretConfig.integratorMin, TurretConfig.integratorMax);
		profiledPid.setTolerance(Math.max(TurretConfig.positionToleranceDeg, 0.0));

		pidController.setPID(nonNegative(TurretConfig.kp), nonNegative(TurretConfig.ki), nonNegative(TurretConfig.kd));

		double v = Math.max(TurretConfig.maxVelocityDegPerSec, MIN_PROFILE_CONSTRAINT);
		double a = Math.max(TurretConfig.maxAccelerationDegPerSec2, MIN_PROFILE_CONSTRAINT);
		if (v != constraintsV || a != constraintsA) {
			profiledPid.setConstraints(new TrapezoidProfile.Constraints(v, a));
			constraintsV = v;
			constraintsA = a;
		}

		feedforward.setKs(TurretConfig.ks);
		feedforward.setKv(nonNegative(TurretConfig.kv));
		feedforward.setKa(nonNegative(TurretConfig.ka));
	}

	// First positive reading on the bus, or the configured nominal voltage if none are.
	private double readBatteryVoltage() {
		try {
			for (VoltageSensor sensor : safeMap.raw().getAll(VoltageSensor.class)) {
				double volts = sensor.getVoltage();
				if (volts > 0.0) {
					return volts;
				}
			}
		} catch (Exception e) {
			orchestrator.warn("battery voltage read failed: " + e.getMessage());
		}
		return TurretConfig.nominalVoltage > 0.0 ? TurretConfig.nominalVoltage : 12.0;
	}

	private static double nonNegative(double value) {
		return Double.isNaN(value) ? 0.0 : Math.max(value, 0.0);
	}

	private static double clamp(double value, double min, double max) {
		return Math.max(min, Math.min(value, max));
	}

	private static double wrapDeg(double degrees) {
		double d = degrees % 360.0;
		if (d > 180.0) {
			d -= 360.0;
		} else if (d <= -180.0) {
			d += 360.0;
		}
		return d;
	}

	// ── tuning & telemetry ────────────────────────────────────────────────────

	/** Bench override: face this absolute angle instead of a cell. Null returns to the cells. */
	public void setManualGoal(Double goal) {
		manualGoal = goal;
	}

	public double getAngleDeg() {
		return angleDeg;
	}

	public double getAimDeg() {
		return aimDeg;
	}

	public double getGoalDeg() {
		return goalDeg;
	}

	public double getSetpointDeg() {
		return setpointDeg;
	}

	public double getSetpointVelocityDegPerSec() {
		return setpointVelDegPerSec;
	}

	public double getErrorDeg() {
		return errorDeg;
	}

	public double getFfVolts() {
		return ffVolts;
	}

	public double getPidVolts() {
		return pidVolts;
	}

	public double getPower() {
		return power;
	}

	/** True when the target is outside the travel range and the turret is stuck at a limit. */
	public boolean isBlockedAtLimit() {
		return blockedAtLimit;
	}

	public double getBatteryVoltage() {
		return batteryVoltage;
	}

	public int getEncoderTicks() {
		return encoderTicks;
	}

	public double getLastCyclePeakErrorDeg() {
		return lastCyclePeakErrorDeg;
	}

	public double getLastCycleSettleErrorDeg() {
		return lastCycleSettleErrorDeg;
	}

	public double getAimOffsetDeg() {
		return aimOffsetDeg;
	}

	/** Primary driver-station line. The extra detail goes in publishVerboseTelemetry. */
	public void publishTelemetry(Telemetry telemetry) {
		telemetry.addData(
				"Turret",
				"%s → %s   aim %.1f°  goal %.1f°  err %+.1f°  pow %+.2f   offs %+.1f°",
				source,
				targetName,
				aimDeg,
				goalDeg,
				errorDeg,
				power,
				aimOffsetDeg);
		// 		telemetry.addData("Cell Distance", dist);
		telemetry.addData("KP", TurretConfig.getKp(errorDeg));
		telemetry.addData("KD", TurretConfig.getKd(errorDeg));
	}

	/** Extra detail, only shown when TurretConfig.verboseTelemetry is on. */
	public void publishVerboseTelemetry(Telemetry telemetry) {
		telemetry.addData(
				"Turret ctrl",
				"ff %+.2fV  pid %+.2fV  setpoint %.1f° @ %.0f°/s  battery %.1fV%s",
				ffVolts,
				pidVolts,
				setpointDeg,
				setpointVelDegPerSec,
				batteryVoltage,
				blockedAtLimit
						? "  BLOCKED AT LIMIT"
						: atLimit ? "  AT LIMIT" : "");
		if (follower != null) {
			Pose pose = follower.pose();
			if (pose != null) {
				telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
			}
		}
	}

	@Override
	public void close() {
		turretServo1.run(m -> m.setPower(0.0));
		turretServo2.run(m -> m.setPower(0.0));
	}

	/** Running average of the most recent |error| samples. */
	private static final class SettleWindow {
		private final double[] samples = new double[SETTLE_WINDOW_SAMPLES];
		private int index;
		private int count;

		void add(double value) {
			samples[index] = value;
			index = (index + 1) % samples.length;
			if (count < samples.length) {
				count++;
			}
		}

		double mean() {
			if (count == 0) {
				return 0.0;
			}
			double sum = 0.0;
			for (int i = 0; i < count; i++) {
				sum += samples[i];
			}
			return sum / count;
		}
	}
}
