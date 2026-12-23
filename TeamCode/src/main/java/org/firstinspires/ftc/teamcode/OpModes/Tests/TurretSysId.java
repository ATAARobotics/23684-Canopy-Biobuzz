package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeDevice;
import com.bylazar.telemetry.JoinedTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;

/**
 * SysId characterization for the turret. Velocity is reported in deg/s (clockwise-positive) to match
 * {@link TurretConfig#countsPerTurretDegree()}, so the fitted ks/kv drop straight into
 * {@link TurretConfig#ks}/{@link TurretConfig#kv}. The turret is a position system, so ka is usually not
 * worth keeping as feedforward; instead the finished run also derives suggested PD gains from the fitted
 * plant (see {@link #publishDerivedGains}). ki is not derived from the plant and is left as-is.
 *
 * <p>Unlike the shooter flywheel, the turret has hard travel limits ({@link TurretConfig#minAngleDeg}/
 * {@link TurretConfig#maxAngleDeg}), so the profile below is sized for bounded travel and a guard cuts
 * power near either limit. Position the turret at {@link TurretConfig#startAngleDeg} (90&deg; by default,
 * e.g. with Turret Power Test) before starting: that is the angle the guard assumes at init, and from
 * there the clockwise headroom is 160&deg;. Fresh battery, turret free to rotate.
 */
@TeleOp(name = "Turret SysId", group = "Tests")
public class TurretSysId extends SysIdCharacterize {

	// Stop pushing this many degrees short of a travel limit; the guard cuts power beyond it.
	private static final double LIMIT_MARGIN_DEG = 15.0;

	// Closed-loop targets for the derived PD suggestion: ~1 Hz natural frequency, critically damped
	// (no overshoot into the travel limits). Deliberately conservative: well under the 120 Hz control
	// loop and the encoder-difference velocity noise, and in the same range as the hand-tuned gains
	// already on the robot, so a suggestion far outside that range signals a bad fit, not a fast turret.
	private static final double TARGET_OMEGA_RAD_S = 6.0;
	private static final double TARGET_ZETA = 1.0;

	private SafeDevice<CRServo> turretServo1;
	private SafeDevice<CRServo> turretServo2;
	private SafeDevice<DcMotorEx> encoder;

	private int zeroTicks;
	private int lastTicks;
	private double lastNanos;
	private boolean haveLast;

	@Override
	protected void setup() {
		turretServo1 = safeMap.device(CRServo.class, "turretServo1");
		turretServo2 = safeMap.device(CRServo.class, "turretServo2");
		encoder = safeMap.device(DcMotorEx.class, "intake");
		// Match Turret: positive power turns the turret clockwise.
		turretServo1.run(
				(s) -> s.setDirection(
						TurretConfig.servo1Reversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		turretServo2.run(
				(s) -> s.setDirection(
						TurretConfig.servo2Reversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		encoder.run(
				(m) -> m.setDirection(
						TurretConfig.encoderReversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		// The turret is positioned at startAngleDeg before init; capture the tick zero there so
		// readPosition() reports degrees in the same frame the travel limits live in.
		zeroTicks = readTicks();
		lastTicks = zeroTicks;
	}

	@Override
	protected String mechanismName() {
		return "turret";
	}

	@Override
	protected void applyPower(double power) {
		turretServo1.run(m -> m.setPower(power));
		turretServo2.run(m -> m.setPower(power));
	}

	@Override
	protected boolean isPowerGuarded(double power) {
		double angle = readPosition();
		return (power > 0.0 && angle >= TurretConfig.maxAngleDeg - LIMIT_MARGIN_DEG)
				|| (power < 0.0 && angle <= TurretConfig.minAngleDeg + LIMIT_MARGIN_DEG);
	}

	@Override
	protected double readPosition() {
		return (readTicks() - zeroTicks) / TurretConfig.countsPerTurretDegree() + TurretConfig.startAngleDeg;
	}

	@Override
	protected double readVelocity() {
		int ticks = readTicks();
		double now = System.nanoTime();
		if (!haveLast) {
			lastTicks = ticks;
			lastNanos = now;
			haveLast = true;
			return 0.0;
		}
		double dt = (now - lastNanos) * 1e-9;
		double dTicks = ticks - lastTicks;
		lastTicks = ticks;
		lastNanos = now;
		if (dt <= 1e-6) {
			return 0.0;
		}
		// Ticks/s → deg/s, clockwise-positive (matches the encoder sign convention).
		return dTicks / dt / TurretConfig.countsPerTurretDegree();
	}

	@Override
	protected void cutPower() {
		turretServo1.run(m -> m.setPower(0.0));
		turretServo2.run(m -> m.setPower(0.0));
	}

	@Override
	protected void publishDerivedGains(double ks, double kv, double ka, JoinedTelemetry joinedTelemetry) {
		// The fit is the plant V = ks·sign(v) + kv·v + ka·a, i.e. Θ/V ≈ 1/(ka·s² + kv·s). PD closing
		// the loop gives ka·θ̈ + (kv+kd)·θ̇ + kp·θ = kp·θ_ref, so matching ωn/ζ form yields
		// kp = ka·ωn² and kd = 2ζωn·ka − kv, in TurretConfig units (V/deg and V/(deg/s)).
		if (!Double.isFinite(ka) || ka <= 0.0 || !Double.isFinite(kv) || kv < 0.0 || ks < 0.0) {
			joinedTelemetry.addData("kp/kd suggested", "invalid fit (ka=%.6f kv=%.6f) - keep current gains", ka, kv);
			return;
		}
		double kp = ka * TARGET_OMEGA_RAD_S * TARGET_OMEGA_RAD_S;
		// kd < 0 would mean the plant's own kv already over-damps the target response; clamp to 0
		// rather than suggesting negative derivative gain.
		double kd = Math.max(0.0, 2.0 * TARGET_ZETA * TARGET_OMEGA_RAD_S * ka - kv);
		joinedTelemetry.addData("kp suggested (V/deg)", "%.4f", kp);
		joinedTelemetry.addData("kd suggested (V/deg/s)", "%.4f", kd);
		joinedTelemetry.addData("ki", "keep current %.4f (not derived)", TurretConfig.ki);
		orchestrator.log(String.format(
				Locale.US,
				"turret suggested PD: kp=%.4f kd=%.4f (omega=%.1f rad/s zeta=%.2f, from ka=%.6f kv=%.6f ks=%.4f)",
				kp,
				kd,
				TARGET_OMEGA_RAD_S,
				TARGET_ZETA,
				ka,
				kv,
				ks));
	}

	// Turret profile: sized for bounded travel from the 90° start (160° clockwise to the limit),
	// not the shared SysIdConfig defaults. The quasistatic ramp peaks at 3 V — above the ~1 V
	// static-friction deadband (ks ≈ 0.98 V) but slow and low enough that travel stays well inside
	// the limit; the 6.5 V step gives a short acceleration burst without travelling far. The limit
	// guard above is the backstop: if a run trips it often (check the CSV position column, now in
	// degrees), lower these voltages or shorten the ramp.
	@Override
	protected double qsRampVolts() {
		return 3.0;
	}

	@Override
	protected double qsRampSec() {
		return 4.0;
	}

	@Override
	protected double stepVolts() {
		return 6.5;
	}

	@Override
	protected double stepSec() {
		return 0.4;
	}

	@Override
	protected double coastSec() {
		return 1.0;
	}

	private int readTicks() {
		try {
			return encoder.call(DcMotorEx::getCurrentPosition);
		} catch (Exception e) {
			orchestrator.warn("turret encoder read failed: " + e.getMessage());
			return lastTicks;
		}
	}
}
