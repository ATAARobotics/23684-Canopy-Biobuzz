package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

/** Turret tunables, edited live from the Panels Configurables dashboard; read them every loop. */
@Configurable
public class TurretConfig {

	// ── Field ────────────────────────────────────────────────────────────────────

	// Y of the field midline in inches; above is the scoring half, below the audience half.
	public static double halfSplitY = 70.5;

	// HIVE cell anchors live in FieldMap as surveyed CAD positions in PedroPathing inches

	// Red audience turret aim point, in Pedro inches.
	// The other three cells are mirrors of this point across the field center lines.
	// Kept separate from FieldMap: FieldMap holds AprilTag cluster anchors, this is where the turret aims.
	public static double redAimX = 57.3594005;
	public static double redAimY = 50.668282;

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

	public static boolean servo1Reversed = false;
	public static boolean servo2Reversed = false;

	// True when the encoder counts backwards as the turret turns clockwise; flips the measured angle sign.
	public static boolean encoderReversed = true;

	// Selects which turret subsystem MainTeleOp runs. false (default) = Turret, aiming from the real
	// follower/odometry (same as MainAuto). true = AngleLockedTurret, the angle-locked band-aid that aims
	// from a faked fixed position per half. Read once at init, so set it before the OpMode starts.
	public static boolean useAngleLockedTurret = false;

	// ── Feedforward (volts, degrees, seconds) ─────────────────────────────────────

	public static double ks = 0.98;
	public static double kv = 0;
	public static double ka = 0;

	// Trapezoid profile limits, degrees/s and degrees/s².
	public static double maxVelocityDegPerSec = 400;
	public static double maxAccelerationDegPerSec2 = 4000.0;

	// Fallback when the battery voltage read fails.
	public static double nominalVoltage = 12.0;

	// ── PID (volts) ───────────────────────────────────────────────────────────────

	public static double kp = 0.055;
	public static double ki = 0.006; // TODO: Check on KI. It really helps but needs prolonged testing to ensure it not fully evil
	public static double kd = 0.0045;

	// Integral acts only within this many degrees of the goal; Infinity disables the check.
	public static double iZone = Double.POSITIVE_INFINITY;

	// Bounds on what the integral term alone may contribute, in volts.
	public static double integratorMin = -1.0;
	public static double integratorMax = 1.0;

	// How close counts as on target, degrees.
	public static double positionToleranceDeg = 1.0;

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

	// Gain Scheduling shenanigans

	private static double[] Angles = {-110, -90, -75, -45, -37, 35.5, 53.5, 70, 90, 120, 150, 180, 210, 240};

	// the KP and KD values should be in the same order as the look up table values
	private static double[] KP = {
		0.044,
		// -110
		0.0465,
		// -90
		0.051,
		// -75
		0.0681,
		// -45
		0.085,
		// -37
		0.085,
		// 35.5
		0.066,
		// 53.5
		0.046,
		// 70
		0.0425,
		// 90
		0.0365,
		// 120
		0.032,
		// 150
		0.0315,
		// 180
		0.0315,
		// 210
		0.0315
		// 240
	};
	private static double[] KD =
			{0.0055, 0.0057, 0.0057, 0.0057, 0.0057, 0.0057, 0.0057, 0.0057, 0.0057, 0.0059, 0.0057, 0.0057, 0.0057, 0.0057};

	public static double interpolate(double angle, double[] gains) {

		if (angle <= Angles[0]) return gains[0];
		if (angle >= Angles[Angles.length - 1]) return gains[gains.length - 1];

		for (int i = 0; i < Angles.length - 1; i++) {
			if (angle <= Angles[i + 1]) {
				double t = (angle - Angles[i]) / (Angles[i + 1] - Angles[i]);
				return gains[i] + t * (gains[i + 1] - gains[i]);
			}
		}
		return gains[gains.length - 1];
	}

	public static double getKp(double angle) {
		return interpolate(angle, KP);
	}

	public static double getKd(double angle) {
		return interpolate(angle, KD);
	}
}
