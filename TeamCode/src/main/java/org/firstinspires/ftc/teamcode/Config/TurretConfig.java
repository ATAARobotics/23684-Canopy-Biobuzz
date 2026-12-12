package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

/** Turret tunables, edited live from the Panels Configurables dashboard; read them every loop. */
@Configurable
public class TurretConfig {

	// ── Field ────────────────────────────────────────────────────────────────────

	// Y of the field midline in inches; above is the scoring half, below the audience half.
	public static double halfSplitY = 70.5;

	// HIVE cell anchors live in FieldMap as surveyed CAD positions in PedroPathing inches

	// ── Turret mechanics ─────────────────────────────────────────────────────────

	// Travel limits, degrees clockwise from straight ahead; power cuts at either end (negative = left).
	public static double minAngleDeg = -130;
	public static double maxAngleDeg = 250;

	// Studica Cypher MAX through-bore encoder, on the encoder gear shaft.
	public static double encoderCountsPerRev = 8192.0;

	// Angle the turret reads at power-on, degrees clockwise from straight ahead. 0 = facing forward.
	// Set this to the physical starting angle (e.g. 90) so the turret reports/holds its real position at
	// init instead of being forced to 0. The first-tick zero is still captured relative to this offset.
	public static double startAngleDeg = 90.0;

	// Gear tooth counts; the encoder gear shares the servo pinion, so these must match the hardware.
	public static double turretGearTeeth = 150.0;

	public static double encoderGearTeeth = 60.0;

	public static double offsetX = -1.1023622;
	public static double offsetY = -0.62992126;

	public static boolean servoReversed = false;

	// Camera yaw relative to the turret, degrees CLOCKWISE-positive (the turret's convention), so the
	// sign is opposite to VisionCameraPose yaw (+ = left). The turret publishes
	// -(turretAngle + cameraMountYawDeg) to vision/setCameraYaw every tick, which overrides the
	// vision/nudgeCameraYaw and vision/setCameraYaw subscribers while the turret runs; calibrate
	// camera yaw here, not on the vision topics.
	public static double cameraMountYawDeg = 0.0;

	// Bias-mode vision aiming (g2/X): a Kalman filter on the odometry X/Y offset, in inches.
	public static double visionBiasInitVarIn2 = 100.0;

	public static double visionBiasProcessVarPerSec = 0.5;

	public static double visionBiasMeasStdIn = 2.0;

	public static double visionBiasMeasRangeScale = 0.02;

	public static double visionBiasGateIn = 18.0;

	// Fixes rejected in a row before the bias re-seeds itself instead of locking vision out.
	public static int visionBiasMaxConsecutiveRejects = 10;

	// Direct-tag vision aiming (g2/B): a Kalman filter on the tag's field azimuth, in degrees.
	// The process variance is what lets the azimuth follow the robot as it translates.
	public static double visionDirectInitVarDeg2 = 100.0;

	public static double visionDirectProcessVarPerSec = 30.0;

	public static double visionDirectGateDeg = 30.0;

	public static int visionDirectMaxConsecutiveRejects = 10;

	// Shared by both vision modes: with no accepted fix this long, the fix counts as lost.
	public static double visionFixTimeoutMs = 500.0;

	// When a vision mode is on but has no fresh fix: true falls back to localization aim, false
	// aims at nothing (the turret holds still) until a fix returns.
	public static boolean visionFallbackToLocalization = false;

	// True when the encoder counts backwards as the turret turns clockwise; flips the measured angle sign.
	public static boolean encoderReversed = true;

	public static boolean angleLocked = false;

	public static double angleLockedAudienceDeg = 90.0;

	public static double angleLockedScoringDeg = 180.0;

	public static double ks = 0.98;

	// Fallback when the battery voltage read fails.
	public static double nominalVoltage = 12.0;

	// ── PID (volts) ───────────────────────────────────────────────────────────────

	public static double kp = 0.055;
	public static double ki = 0.006; // TODO: Check on KI. It really helps but needs prolonged testing to ensure it not fully evil
	public static double kd = 0.0045;

	// ── Telemetry ─────────────────────────────────────────────────────────────────

	// True adds the extra turret control telemetry.
	public static boolean verboseTelemetry = true;

	// ── Tuning OpMode step cycle ──────────────────────────────────────────────────

	public static double cycleBaseDeg = -1.0;
	public static double cycleTargetDeg = 90.0;
	public static double cycleHalfPeriodSec = 2.0;

	private TurretConfig() {}

	/** Encoder counts per turret degree, derived from the gear tooth counts above. */
	public static double countsPerTurretDegree() {
		double rev = encoderCountsPerRev * (turretGearTeeth / Math.max(encoderGearTeeth, 1e-9));
		return rev / 360.0;
	}

	/** Degrees per encoder count; the inverse of the above conversion. */
	public static double degreesPerCount() {
		return 360.0 / (encoderCountsPerRev * (turretGearTeeth / Math.max(encoderGearTeeth, 1e-9)));
	}
}
