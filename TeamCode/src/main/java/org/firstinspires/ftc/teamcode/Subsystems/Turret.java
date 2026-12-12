package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.control.controller.PIDController;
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
import org.firstinspires.ftc.teamcode.Subsystems.Vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.ClusterTarget;

/**
 * Aims the turret at our alliance's HIVE cell from the cell's field position and the robot pose, or from AprilTag
 * vision when a vision mode is on (g2/X bias, g2/B direct-tag). A manual goal overrides all of it. Angles grow
 * clockwise from straight ahead.
 */

@Configurable
public class Turret extends Node {

	public static final String SOURCE_LOCALIZATION = "LOCALIZATION";
	public static final String SOURCE_VISION_BIAS = "VISION_BIAS";
	public static final String SOURCE_VISION_DIRECT = "VISION_DIRECT";
	public static final String SOURCE_ANGLE_LOCKED = "ANGLE_LOCKED";
	public static final String SOURCE_MANUAL = "MANUAL";
	public static final String SOURCE_OFF = "OFF";

	// Topic published by the pose resets (g1 dpad, g2/A) to clear the driver's manual aim offset and
	// everything vision has learned from the old pose.
	public static final String RESET_OFFSETS_TOPIC = "turret/resetOffsets";

	/** How vision aiming (if any) corrects the turret. Starts OFF (plain localization). */
	public enum VisionMode {
		OFF,
		BIAS,
		DIRECT_TAG
	}

	// Stop pushing once the turret is this close to a limit.
	private static final double LIMIT_EPS_DEG = 0.5;
	// How close to a limit the turret must be, in degrees, to count as "blocked" when the target sits
	// outside the travel range and cannot be reached.
	private static final double LIMIT_BLOCK_BAND_DEG = 3.0;
	// 25 ticks is 0.5 s at 50 Hz. The voltage read is the slow part.
	private static final int BATTERY_REFRESH_TICKS = 25;
	// Number of |error| samples behind the settle reading on the tuning screen.
	private static final int SETTLE_WINDOW_SAMPLES = 25;

	private final SafeDevice<CRServo> turretServo;
	private final SafeDevice<DcMotorEx> encoderMotor;
	private final SafeHardwareMap safeMap;
	// Null on the tuner: the tuning OpMode has no odometry.
	private final Follower follower;
	private final AprilTagVision vision;
	// Gamepad that owns the aim offset: "g2".
	private final String inputPrefix;
	// Alliance this turret aims for: 'B' or 'R'. Comes from the running OpMode's Team (getTeam().allianceLetter()),
	// so BlueTeleOp aims at the blue cell instead of a stale config default.
	private final char allianceLetter;

	private final PIDController pidController;

	// Driver-set during a run. Instance state, not Panels statics, which outlive a match.
	private volatile double aimOffsetDeg;
	private volatile VisionMode visionMode = VisionMode.OFF;

	private static final int SAMPLE_RING_SIZE = 128;

	private final long[] sampleNanos = new long[SAMPLE_RING_SIZE];
	private final double[] sampleX = new double[SAMPLE_RING_SIZE];
	private final double[] sampleY = new double[SAMPLE_RING_SIZE];
	private final double[] sampleHeadingDeg = new double[SAMPLE_RING_SIZE];
	private final double[] sampleTurretDeg = new double[SAMPLE_RING_SIZE];
	private int sampleHead;
	private int sampleCount;

	private long lastProcessedAcquisitionNanos = -1;
	private long lastFixNanos;
	private long lastFixAcquisitionNanos;
	private double biasX;
	private double biasY;
	private double biasVarX;
	private double biasVarY;
	private boolean biasInitialized;
	private int biasRejectStreak;
	private double anchorX;
	private double anchorY;
	private String anchorName = "—";

	// Direct-tag mode state: the filtered field azimuth of the tag, in degrees CCW from +X.
	private double filteredAzimuthDeg;
	private double azimuthVarDeg2;
	private boolean azimuthInitialized;
	private String azimuthClusterName;
	private int azimuthRejectStreak;
	private long lastDirectFixNanos;
	private long lastDirectAcquisitionNanos;
	private double lastDirectRangeIn;

	// Set by resetOffsets (any thread); the control loop clears the vision state on its own thread.
	private volatile long visionResetNanos = Long.MIN_VALUE;
	private volatile boolean visionResetPending;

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

	// Whether the previous tick had a target. Re-acquiring one re-seeds the PID.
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
	private volatile double staticFrictionVolts;
	private volatile double pidVolts;
	private volatile double power;
	private volatile boolean atLimit;
	// True when the target sits outside the travel range and the turret is pinned against a limit.
	private volatile boolean blockedAtLimit;
	// Whether the current aim has a copy inside the travel range; refreshed each tick in track().
	private boolean goalReachable = true;
	private volatile int encoderTicks;
	// Why vision aiming did / did not produce an aim on the last tick, and what the last camera
	// fix did. Published so a dead vision mode can be told apart from a dead toggle on the spot.
	private volatile String visionDiag = "OFF";
	private volatile String visionFixDiag = "—";
	private volatile String source = SOURCE_OFF;
	private volatile String targetName = "—";
	private volatile double dist;

	public Turret(
			Orchestrator orchestrator,
			SafeHardwareMap safeMap,
			SafeDevice<CRServo> turretServo,
			SafeDevice<DcMotorEx> encoderMotor,
			Follower follower,
			AprilTagVision vision,
			String inputPrefix,
			char allianceLetter) {
		super(orchestrator);
		this.safeMap = safeMap;
		this.turretServo = turretServo;
		this.encoderMotor = encoderMotor;
		this.follower = follower;
		this.vision = vision;
		this.inputPrefix = inputPrefix;
		this.allianceLetter = allianceLetter;

		this.turretServo.run(
				(s) -> s.setDirection(TurretConfig.servoReversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		this.encoderMotor.run(
				(m) -> m.setDirection(
						TurretConfig.encoderReversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));

		this.pidController = new PIDController(0, 0, 0);
	}

	@RunPeriodically(hz = 120, hardware = true)
	public void controlLoop() {
		double angle = measureAngle();

		recordSample(angle);
		Aim aim = computeAim();
		boolean hasTarget = aim != null;
		double goal = hasTarget ? track(angle, aim) : holdPosition(angle);
		hadTarget = hasTarget;
		if (hasTarget) {
			recordCycle(goal);
		}

		refreshBattery();
		double commandedVolts = pidVolts + staticFrictionVolts;

		atLimit = false;
		double power = hasTarget ? toPower(commandedVolts) : 0.0;

		// Test the commanded volts, not the servo power: servo direction is applied at init
		// (TurretConfig.servoReversed), so positive volts raise the measured angle either way.
		// Testing power instead would cut the volts that back the turret off a limit when the
		// servo is reversed, latching it at the travel end.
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
			turretServo.raw().setPower(power);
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

	// Nothing to aim at: hold still and reset the PID. Without this, the next target would start
	// from a stale integrator.
	private double holdPosition(double angle) {
		pidController.reset();
		pidVolts = 0.0;
		staticFrictionVolts = 0.0;
		errorDeg = 0.0;
		return angle;
	}

	// Pick the goal inside the travel range, then advance the PID by one tick.
	// Re-seed (reset) the PID on the first tick and whenever a target is re-acquired.
	private double track(double angle, Aim aim) {
		goalReachable = isReachable(aim.angleDeg);
		double goal = selectGoal(aim.angleDeg, angle);
		if (!goalInitialized || !hadTarget) {
			pidController.reset();
		}
		refreshController();
		pidVolts = pidController.calculate(angle, goal);
		errorDeg = goal - angle;
		staticFrictionVolts = TurretConfig.ks * Math.signum(pidVolts);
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
		orchestrator.publish("turret/pidVolts", pidVolts);
		orchestrator.publish("turret/power", servoPower);
		orchestrator.publish("turret/source", source);
		orchestrator.publish("turret/targetName", targetName);
		orchestrator.publish("turret/offsetAimDeg", aimOffsetDeg);
		orchestrator.publish("turret/atLimit", atLimit);
		orchestrator.publish("turret/blockedAtLimit", blockedAtLimit);
		orchestrator.publish("turret/visionAiming", visionMode != VisionMode.OFF);
		orchestrator.publish("turret/visionMode", visionMode.name());
		orchestrator.publish("turret/visionDiag", visionDiag);
		orchestrator.publish("turret/visionFixDiag", visionFixDiag);
		orchestrator.publish("turret/Range", dist);
		// The camera rides on the turret, so vision yaw (CCW-positive) is the negated turret angle
		// (CW-positive) plus the mount offset. This overrides the vision yaw topics every tick.
		orchestrator.publish("vision/setCameraYaw", -(angle + TurretConfig.cameraMountYawDeg));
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
		if (visionResetPending) {
			clearVisionState();
			visionResetPending = false;
		}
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
		if (TurretConfig.angleLocked) {
			String half = fieldHalf();
			if (half == null) {
				return null;
			}
			if (cell != null && pose != null) {
				dist = Math.hypot(cell[0] - pose.x(), cell[1] - pose.y()) * 2.54;
			}
			double fixed =
					"SCORING".equals(half) ? TurretConfig.angleLockedScoringDeg : TurretConfig.angleLockedAudienceDeg;
			return new Aim(fixed + aimOffsetDeg, SOURCE_ANGLE_LOCKED, "ANGLE_LOCKED(" + half + ")");
		}
		if (visionMode != VisionMode.OFF && vision != null && pose != null) {
			Aim visionAim = visionAim(pose);
			if (visionAim != null) {
				return visionAim;
			}
		} else {
			visionDiag = vision == null ? "NO_VISION" : "OFF";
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

	private Aim visionAim(Pose pose) {
		ClusterTarget cluster = bestCluster();
		if (cluster == null) {
			visionDiag = "NO_CLUSTER targets=" + vision.getTargets().size() + " half=" + fieldHalf();
			return null;
		}
		if (cluster.acquisitionNanos != lastProcessedAcquisitionNanos) {
			lastProcessedAcquisitionNanos = cluster.acquisitionNanos;
			processFix(cluster);
		}
		if (visionMode == VisionMode.DIRECT_TAG) {
			return directAim(pose);
		}
		if (visionMode == VisionMode.BIAS) {
			return biasAim(pose);
		}
		return null;
	}

	// Bias mode: aim at the anchor from the odometry pose corrected by the learned offset.
	private Aim biasAim(Pose pose) {
		if (lastFixNanos == 0 || System.nanoTime() - lastFixNanos > TurretConfig.visionFixTimeoutMs * 1_000_000.0) {
			visionDiag = lastFixNanos == 0 ? "BIAS_NO_FIX" : "BIAS_TIMEOUT";
			return null;
		}
		visionDiag = "BIAS_OK";
		double dx = anchorX - (pose.x() + biasX);
		double dy = anchorY - (pose.y() + biasY);
		double bearing = wrapDeg(Math.toDegrees(pose.heading() - Math.atan2(dy, dx)));
		dist = Math.hypot(dx, dy) * 2.54;
		return new Aim(bearing + aimOffsetDeg, SOURCE_VISION_BIAS, anchorName);
	}

	// Direct-tag mode: aim at the tag from its filtered field azimuth and the current heading only.
	// Odometry X/Y never enter, so a constant heading error cancels (it shifts both the measured
	// azimuth and the current heading by the same amount).
	private Aim directAim(Pose pose) {
		if (!azimuthInitialized || lastDirectFixNanos == 0) {
			visionDiag = "DIRECT_NO_FIX";
			return null;
		}
		if (System.nanoTime() - lastDirectFixNanos > TurretConfig.visionFixTimeoutMs * 1_000_000.0) {
			visionDiag = "DIRECT_TIMEOUT";
			return null;
		}
		visionDiag = "DIRECT_OK";
		double bearing = wrapDeg(Math.toDegrees(pose.heading()) - filteredAzimuthDeg);
		dist = lastDirectRangeIn * 2.54;
		return new Aim(bearing + aimOffsetDeg, SOURCE_VISION_DIRECT, azimuthClusterName);
	}

	private void processFix(ClusterTarget cluster) {
		// A frame acquired before the last pose reset can only pair with pre-reset samples; drop it.
		if (cluster.acquisitionNanos < visionResetNanos) {
			visionFixDiag = "DROPPED_PRERESET";
			return;
		}
		int idx = nearestSample(cluster.acquisitionNanos);
		if (idx < 0) {
			visionFixDiag = "NO_SAMPLE";
			return;
		}
		if (visionMode == VisionMode.DIRECT_TAG) {
			processDirectFix(cluster, idx);
		} else if (visionMode == VisionMode.BIAS) {
			processBiasFix(cluster, idx);
		}
	}

	// Target azimuth in the field frame (degrees CCW from +X) at picture time: robot heading then,
	// minus the turret and camera-mount angles then (both clockwise-positive), plus the
	// camera-relative bearing to the tag.
	private double measuredAzimuthDeg(ClusterTarget cluster, int idx) {
		return wrapDeg(sampleHeadingDeg[idx] - sampleTurretDeg[idx] - TurretConfig.cameraMountYawDeg + levelBearingDeg(cluster));
	}

	// Left/right angle to the tag in level ground terms, degrees CCW-positive from the camera axis.
	// cluster.rawBearing is measured in the tilted camera frame, so undo the mount elevation the
	// same way TargetingMath.resolve does; this pairs consistently with
	// resolved.horizontalDistance, which is tilt-corrected.
	private double levelBearingDeg(ClusterTarget cluster) {
		double elRad = Math.toRadians(vision.getCameraPose().getElevation());
		double forward = cluster.rawY * Math.cos(elRad) - cluster.rawZ * Math.sin(elRad);
		return Math.toDegrees(Math.atan2(-cluster.rawX, forward));
	}

	// One camera fix becomes a measured odometry offset: step back from the known anchor by the
	// measured range along the measured azimuth, then compare with where odometry thought we were.
	private void processBiasFix(ClusterTarget cluster, int idx) {
		double phiDeg = measuredAzimuthDeg(cluster, idx);
		double phiRad = Math.toRadians(phiDeg);
		boolean scoring = cluster.name.toUpperCase(Locale.US).contains("SCORING");
		FieldMap.Cluster anchor = FieldMap.forCell(allianceLetter == 'B', scoring);
		double rangeIn = cluster.resolved.horizontalDistance;
		double measX = anchor.x - rangeIn * Math.cos(phiRad) - sampleX[idx];
		double measY = anchor.y - rangeIn * Math.sin(phiRad) - sampleY[idx];
		boolean reinitialized = false;
		if (!biasInitialized) {
			biasVarX = Math.max(TurretConfig.visionBiasInitVarIn2, 0.0);
			biasVarY = Math.max(TurretConfig.visionBiasInitVarIn2, 0.0);
			biasInitialized = true;
		} else if (Math.hypot(measX - biasX, measY - biasY) > TurretConfig.visionBiasGateIn) {
			// The gate is an absolute distance, so rejecting never relaxes it: a moved true offset
			// (pose reset, bad first fix) would lock vision out for the whole OpMode. A long run
			// of agreeing rejects re-seeds the bias instead.
			biasRejectStreak++;
			if (biasRejectStreak < Math.max(1, TurretConfig.visionBiasMaxConsecutiveRejects)) {
				visionFixDiag = "BIAS_GATE_REJECT_" + biasRejectStreak;
				return;
			}
			biasX = measX;
			biasY = measY;
			biasVarX = Math.max(TurretConfig.visionBiasInitVarIn2, 0.0);
			biasVarY = Math.max(TurretConfig.visionBiasInitVarIn2, 0.0);
			biasRejectStreak = 0;
			reinitialized = true;
		}
		if (!reinitialized) {
			biasRejectStreak = 0;
			double dtSec = lastFixAcquisitionNanos == 0
					? 0.0
					: Math.max((cluster.acquisitionNanos - lastFixAcquisitionNanos) / 1e9, 0.0);
			biasVarX += Math.max(TurretConfig.visionBiasProcessVarPerSec, 0.0) * dtSec;
			biasVarY += Math.max(TurretConfig.visionBiasProcessVarPerSec, 0.0) * dtSec;
			double measStd = Math.max(TurretConfig.visionBiasMeasStdIn, 0.0) + Math.max(TurretConfig.visionBiasMeasRangeScale, 0.0) * rangeIn;
			double measVar = measStd * measStd;
			if (measVar <= 0.0) {
				visionFixDiag = "BIAS_NO_MEAS_VAR";
				return;
			}
			double gainX = biasVarX / (biasVarX + measVar);
			double gainY = biasVarY / (biasVarY + measVar);
			biasX += gainX * (measX - biasX);
			biasY += gainY * (measY - biasY);
			biasVarX *= 1.0 - gainX;
			biasVarY *= 1.0 - gainY;
		}
		anchorX = anchor.x;
		anchorY = anchor.y;
		anchorName = anchor.name;
		lastFixAcquisitionNanos = cluster.acquisitionNanos;
		lastFixNanos = System.nanoTime();
		visionFixDiag = reinitialized ? "BIAS_RESEEDED" : "BIAS_FIX_OK";
	}

	// The tag is fixed, so its field azimuth only moves as the robot translates. Filter that one
	// angle (with process noise for the translation) instead of the camera-relative bearing, which
	// also moves as the turret itself turns.
	private void processDirectFix(ClusterTarget cluster, int idx) {
		double phiMeas = measuredAzimuthDeg(cluster, idx);
		if (!azimuthInitialized || !cluster.name.equals(azimuthClusterName)) {
			// First sighting, or the best cluster changed: the azimuth legitimately jumps, relearn.
			filteredAzimuthDeg = phiMeas;
			azimuthVarDeg2 = Math.max(TurretConfig.visionDirectInitVarDeg2, 0.0);
			azimuthInitialized = true;
			azimuthClusterName = cluster.name;
			azimuthRejectStreak = 0;
			acceptDirectFix(cluster);
			return;
		}
		double delta = wrapDeg(phiMeas - filteredAzimuthDeg);
		if (Math.abs(delta) > TurretConfig.visionDirectGateDeg) {
			azimuthRejectStreak++;
			if (azimuthRejectStreak < Math.max(1, TurretConfig.visionDirectMaxConsecutiveRejects)) {
				visionFixDiag = "DIRECT_GATE_REJECT_" + azimuthRejectStreak;
				return;
			}
			filteredAzimuthDeg = phiMeas;
			azimuthVarDeg2 = Math.max(TurretConfig.visionDirectInitVarDeg2, 0.0);
			azimuthRejectStreak = 0;
			acceptDirectFix(cluster);
			return;
		}
		azimuthRejectStreak = 0;
		double dtSec = lastDirectAcquisitionNanos == 0
				? 0.0
				: Math.max((cluster.acquisitionNanos - lastDirectAcquisitionNanos) / 1e9, 0.0);
		azimuthVarDeg2 += Math.max(TurretConfig.visionDirectProcessVarPerSec, 0.0) * dtSec;
		// Same camera noise model as bias mode, expressed as an angle at this range.
		double rangeIn = Math.max(cluster.resolved.horizontalDistance, 1e-9);
		double measStdIn = Math.max(TurretConfig.visionBiasMeasStdIn, 0.0) + Math.max(TurretConfig.visionBiasMeasRangeScale, 0.0) * rangeIn;
		double measStdDeg = Math.toDegrees(Math.atan2(measStdIn, rangeIn));
		double measVar = measStdDeg * measStdDeg;
		if (measVar <= 0.0) {
			visionFixDiag = "DIRECT_NO_MEAS_VAR";
			return;
		}
		double gain = azimuthVarDeg2 / (azimuthVarDeg2 + measVar);
		filteredAzimuthDeg = wrapDeg(filteredAzimuthDeg + gain * delta);
		azimuthVarDeg2 *= 1.0 - gain;
		acceptDirectFix(cluster);
	}

	private void acceptDirectFix(ClusterTarget cluster) {
		lastDirectAcquisitionNanos = cluster.acquisitionNanos;
		lastDirectFixNanos = System.nanoTime();
		lastDirectRangeIn = cluster.resolved.horizontalDistance;
		visionFixDiag = "DIRECT_FIX_OK";
	}

	// Throw away everything vision learned from the old pose: bias, direct azimuth, and the sample
	// history a pre-reset frame could pair against. Runs on the control-loop thread.
	private void clearVisionState() {
		sampleHead = 0;
		sampleCount = 0;
		lastProcessedAcquisitionNanos = -1;
		biasX = 0.0;
		biasY = 0.0;
		biasVarX = 0.0;
		biasVarY = 0.0;
		biasInitialized = false;
		biasRejectStreak = 0;
		anchorX = 0.0;
		anchorY = 0.0;
		anchorName = "—";
		lastFixNanos = 0;
		lastFixAcquisitionNanos = 0;
		filteredAzimuthDeg = 0.0;
		azimuthVarDeg2 = 0.0;
		azimuthInitialized = false;
		azimuthClusterName = null;
		azimuthRejectStreak = 0;
		lastDirectFixNanos = 0;
		lastDirectAcquisitionNanos = 0;
		lastDirectRangeIn = 0.0;
	}

	private void recordSample(double turretDeg) {
		if (follower == null) {
			return;
		}
		Pose pose = follower.pose();
		if (pose == null) {
			return;
		}
		pose = pose.compose(new Pose(TurretConfig.offsetX, TurretConfig.offsetY, 0.0));
		int idx = sampleHead;
		sampleNanos[idx] = System.nanoTime();
		sampleX[idx] = pose.x();
		sampleY[idx] = pose.y();
		sampleHeadingDeg[idx] = Math.toDegrees(pose.heading());
		sampleTurretDeg[idx] = turretDeg;
		sampleHead = (sampleHead + 1) % SAMPLE_RING_SIZE;
		if (sampleCount < SAMPLE_RING_SIZE) {
			sampleCount++;
		}
	}

	private int nearestSample(long nanos) {
		int best = -1;
		long bestDiff = Long.MAX_VALUE;
		for (int k = 0; k < sampleCount; k++) {
			int idx = (sampleHead - 1 - k + SAMPLE_RING_SIZE * 2) % SAMPLE_RING_SIZE;
			long diff = Math.abs(sampleNanos[idx] - nanos);
			if (diff < bestDiff) {
				bestDiff = diff;
				best = idx;
			}
		}
		return best;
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
		FieldMap.Cluster cell = FieldMap.forCell(allianceLetter == 'B', "SCORING".equals(half));
		return new double[] {cell.x, cell.y};
	}

	private ClusterTarget bestCluster() {
		String half = fieldHalf();
		ClusterTarget best = null;
		for (ClusterTarget cluster : vision.getTargets()) {
			if (cluster == null || !cluster.usable()) {
				continue;
			}
			if (half != null && !cluster.name.toUpperCase(Locale.US).contains(half)) {
				continue;
			}
			if (best == null || cluster.resolved.range < best.resolved.range) {
				best = cluster;
			}
		}
		return best;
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

	// g2/X toggles bias-mode vision aiming, g2/B toggles direct-tag vision aiming. The modes are
	// exclusive and both start off, so turning one on turns the other off; both off is localization.
	@SubscribedTo(topic = "g2/x/rising")
	public void g2ToggleVisionBias() {
		if ("g2".equals(inputPrefix)) {
			visionMode = visionMode == VisionMode.BIAS ? VisionMode.OFF : VisionMode.BIAS;
		}
	}

	@SubscribedTo(topic = "g2/b/rising")
	public void g2ToggleVisionDirectTag() {
		if ("g2".equals(inputPrefix)) {
			visionMode = visionMode == VisionMode.DIRECT_TAG ? VisionMode.OFF : VisionMode.DIRECT_TAG;
		}
	}

	/**
	 * Clears the manual aim correction and all learned vision state. Fired when the robot resets to a
	 * field pose. The loop thread does the clearing (see clearVisionState); frames acquired before
	 * this reset are dropped by processFix.
	 */
	@SubscribedTo(topic = RESET_OFFSETS_TOPIC)
	public void resetOffsets() {
		aimOffsetDeg = 0.0;
		visionResetNanos = System.nanoTime();
		visionResetPending = true;
	}

	// 1° per press.
	private void nudgeAim(double direction) {
		aimOffsetDeg += direction;
	}

	// ── helpers ───────────────────────────────────────────────────────────────────

	// Push the live Panels gains into the controller so edits land immediately.
	private void refreshController() {
		pidController.setPID(nonNegative(TurretConfig.kp), nonNegative(TurretConfig.ki), nonNegative(TurretConfig.kd));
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

	public double getErrorDeg() {
		return errorDeg;
	}

	public double getPidVolts() {
		return pidVolts;
	}

	public double getStaticFrictionVolts() {
		return staticFrictionVolts;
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

	public VisionMode getVisionMode() {
		return visionMode;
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
		telemetry.addData("Cell Distance", dist);
	}

	/** Extra detail, only shown when TurretConfig.verboseTelemetry is on. */
	public void publishVerboseTelemetry(Telemetry telemetry) {
		telemetry.addData("Vision mode", "%s  diag %s  fix %s", visionMode, visionDiag, visionFixDiag);
		telemetry.addData(
				"Turret ctrl",
				"pid %+.2fV  friction %+.2fV  battery %.1fV%s",
				pidVolts,
				staticFrictionVolts,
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
		turretServo.run(m -> m.setPower(0.0));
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
