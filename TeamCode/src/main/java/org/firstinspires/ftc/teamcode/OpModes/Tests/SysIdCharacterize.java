package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeOpMode;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.Config.SysIdConfig;

/**
 * WPILib-style SysId characterization for an FTC mechanism. Runs four open-loop voltage segments
 * (quasistatic forward/reverse, dynamic forward/reverse), logs (t, volts, position, velocity), then fits
 * the DC-motor model
 *
 * <pre>V = ks·sign(v) + kv·v + ka·a</pre>
 *
 * by ordinary least squares and reports ks/kv/ka. Drop the results into {@code SimpleMotorFeedforward}:
 * the turret consumes the volt fit directly, while the Shooter adds its feedforward straight to motor
 * power and takes the duty-scaled equivalents (fit / average battery) printed alongside it.
 *
 * <p>Subclasses supply the device hooks; this base owns the segment sequence, battery-voltage scaling,
 * sample logging, the regression, and CSV output. Velocity must be reported in the same unit the
 * feedforward consumes (Shooter: RPM; Turret: deg/s), so kv/ka come out in matching units.
 */
public abstract class SysIdCharacterize extends SafeOpMode {

	private enum Seg {
		SETTLE,
		QS_FWD,
		COAST1,
		QS_REV,
		COAST2,
		DYN_FWD,
		COAST3,
		DYN_REV,
		COAST4,
		DONE
	}

	private static final class Sample {
		final double t;
		final double volts;
		final double pos;
		final double vel;
		final Seg seg;
		// True when the travel-limit guard cut power for this sample; excluded from the fit.
		final boolean excluded;

		Sample(double t, double volts, double pos, double vel, Seg seg, boolean excluded) {
			this.t = t;
			this.volts = volts;
			this.pos = pos;
			this.vel = vel;
			this.seg = seg;
			this.excluded = excluded;
		}
	}

	/** Half-window (samples) for the central-difference acceleration in {@link #regress()}. */
	private static final int ACCEL_WINDOW = 10;

	private final List<Sample> samples = new ArrayList<>();

	private JoinedTelemetry joinedTelemetry;

	private Seg seg = Seg.SETTLE;
	private double batterySum;
	private int batterySamples;
	private double segStartNanos;
	private double t0Nanos;
	private double[] result;
	private String csvPath;

	// ── device hooks ─────────────────────────────────────────────────────────────

	/** Resolve hardware. Called once from onSafeInit. */
	protected abstract void setup();

	/** Short mechanism name, used in telemetry and the CSV file name. */
	protected abstract String mechanismName();

	/** Apply an open-loop duty cycle in [-1, 1] (already scaled from volts by the base). */
	protected abstract void applyPower(double power);

	/** Current position in the mechanism's native unit (ticks). */
	protected abstract double readPosition();

	/** Current velocity in the unit the feedforward consumes (Shooter: RPM, Turret: deg/s). */
	protected abstract double readVelocity();

	/** Cut power to the mechanism. */
	protected abstract void cutPower();

	/**
	 * Travel-limit guard for bounded mechanisms (Turret): true when the mechanism is at a travel
	 * limit in the direction of the commanded power. The base cuts power for that loop and excludes
	 * the sample from the fit, since the logged volts no longer match what the (stopped) mechanism
	 * sees. Default false (unbounded mechanisms like the Shooter never guard).
	 */
	protected boolean isPowerGuarded(double power) {
		return false;
	}

	/**
	 * Publish controller gains derived from the fit (e.g. Turret PD from its plant model). Called
	 * from finish() with the fitted ks/kv/ka. Default no-op (Shooter consumes the fit directly).
	 */
	protected void publishDerivedGains(double ks, double kv, double ka, JoinedTelemetry joinedTelemetry) {}

	// ── segment profile (per-mechanism overrides of the shared SysIdConfig defaults) ──

	/** Peak quasistatic ramp voltage (V). */
	protected double qsRampVolts() {
		return SysIdConfig.vMax;
	}

	/** Quasistatic ramp duration (s). */
	protected double qsRampSec() {
		return SysIdConfig.rampSec;
	}

	/** Dynamic step voltage (V). */
	protected double stepVolts() {
		return SysIdConfig.vStep;
	}

	/** Dynamic step duration (s). */
	protected double stepSec() {
		return SysIdConfig.stepSec;
	}

	/** Coast (0 V) duration between segments (s). */
	protected double coastSec() {
		return SysIdConfig.coastSec;
	}

	// ── lifecycle ────────────────────────────────────────────────────────────────

	@Override
	protected void onSafeInit() {
		setup();
		joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
		t0Nanos = System.nanoTime();
		segStartNanos = t0Nanos;
	}

	@Override
	protected void onSafeLoop() {
		if (seg == Seg.DONE) {
			return; // results already published; hold them on screen
		}

		double now = System.nanoTime();
		double segElapsed = (now - segStartNanos) * 1e-9;

		if (segElapsed >= durationOf(seg)) {
			seg = next(seg);
			segStartNanos = now;
			segElapsed = 0.0;
			if (seg == Seg.DONE) {
				finish();
				return;
			}
		}

		double volts = voltsFor(seg, segElapsed);
		double battery = readBatteryVolts();
		batterySum += battery;
		batterySamples++;
		double power = SysIdConfig.clamp(volts / Math.max(battery, 1e-6), -1.0, 1.0);
		boolean guarded = volts != 0.0 && isPowerGuarded(power);
		if (guarded) {
			volts = 0.0;
			power = 0.0;
			cutPower();
		} else {
			applyPower(power);
		}

		double pos = readPosition();
		double vel = readVelocity();
		double t = (now - t0Nanos) * 1e-9;
		samples.add(new Sample(t, volts, pos, vel, seg, guarded));

		joinedTelemetry.addData("Segment", seg);
		if (guarded) {
			joinedTelemetry.addData("Limit guard", "power cut at travel limit");
		}
		joinedTelemetry.addData("Volts", "%+.2f V  (power %+.2f)", volts, power);
		joinedTelemetry.addData("Velocity", "%+.1f", vel);
		joinedTelemetry.addData("Position", "%+.1f", pos);
		joinedTelemetry.addData("Battery", "%.1f V", battery);
		joinedTelemetry.addData("Samples", samples.size());
		joinedTelemetry.update();
	}

	@Override
	protected void onSafeStop() {
		cutPower();
	}

	// ── segment profile ──────────────────────────────────────────────────────────

	private static Seg next(Seg s) {
		switch (s) {
			case SETTLE:
				return Seg.QS_FWD;
			case QS_FWD:
				return Seg.COAST1;
			case COAST1:
				return Seg.QS_REV;
			case QS_REV:
				return Seg.COAST2;
			case COAST2:
				return Seg.DYN_FWD;
			case DYN_FWD:
				return Seg.COAST3;
			case COAST3:
				return Seg.DYN_REV;
			case DYN_REV:
				return Seg.COAST4;
			case COAST4:
				return Seg.DONE;
			default:
				return Seg.DONE;
		}
	}

	private double durationOf(Seg s) {
		switch (s) {
			case SETTLE:
				return SysIdConfig.settleSec;
			case QS_FWD:
			case QS_REV:
				return qsRampSec();
			case DYN_FWD:
			case DYN_REV:
				return stepSec();
			case COAST1:
			case COAST2:
			case COAST3:
			case COAST4:
				return coastSec();
			default:
				return 0.0;
		}
	}

	private double voltsFor(Seg s, double elapsed) {
		switch (s) {
			case QS_FWD:
				return qsRampVolts() * (elapsed / Math.max(qsRampSec(), 1e-6));
			case QS_REV:
				return -qsRampVolts() * (elapsed / Math.max(qsRampSec(), 1e-6));
			case DYN_FWD:
				return stepVolts();
			case DYN_REV:
				return -stepVolts();
			default:
				return 0.0;
		}
	}

	// ── finish: regress, report, persist ─────────────────────────────────────────

	private void finish() {
		cutPower();
		result = regress();
		writeCsv();

		double ks = result[0];
		double kv = result[1];
		double ka = result[2];

		joinedTelemetry.addData("SysId done", "%d samples", samples.size());
		joinedTelemetry.addData("ks (V)", "%.4f", ks);
		joinedTelemetry.addData("kv", "%.6f", kv);
		joinedTelemetry.addData("ka", "%.6f", ka);
		// Duty-cycle equivalents (fit / average battery): mechanisms whose feedforward is
		// added straight to motor power (Shooter) consume these units, not volts.
		double avgBattery = batterySamples > 0 ? batterySum / batterySamples : 12.0;
		joinedTelemetry.addData("ks duty", "%.4f", ks / avgBattery);
		joinedTelemetry.addData("kv duty", "%.8f", kv / avgBattery);
		joinedTelemetry.addData("ka duty", "%.8f", ka / avgBattery);
		publishDerivedGains(ks, kv, ka, joinedTelemetry);
		if (csvPath != null) {
			joinedTelemetry.addData("csv", csvPath);
		}
		joinedTelemetry.update();

		orchestrator.log(String.format(
				Locale.US,
				"sysid %s: ks=%.4f kv=%.6f ka=%.6f (%d samples)",
				mechanismName(),
				ks,
				kv,
				ka,
				samples.size()));
	}

	/**
	 * Ordinary least squares fit of V = ks·sign(v) + kv·v + ka·a over the powered (quasistatic/dynamic)
	 * segments only. Returns {ks, kv, ka}.
	 *
	 * <p>Acceleration is a central difference of velocity over ±{@link #ACCEL_WINDOW} samples
	 * (~±0.1 s): a one-step backward difference amplifies the quantized, laggy velocity signal
	 * (42.9 RPM steps on the shooter) into huge acceleration spikes that collapse the fit.
	 *
	 * <p>Settle/coast samples are excluded: at 0 V the driver floats the motor, so coast-down is not
	 * the powered model (no back-EMF braking current) and including it biases kv/ka.
	 */
	private double[] regress() {
		double s00 = 0, s01 = 0, s02 = 0, s11 = 0, s12 = 0, s22 = 0;
		double b0 = 0, b1 = 0, b2 = 0;

		for (int i = 0; i < samples.size(); i++) {
			Sample s = samples.get(i);
			if (!isPowered(s.seg) || s.excluded) {
				continue;
			}

			int lo = Math.max(0, i - ACCEL_WINDOW);
			int hi = Math.min(samples.size() - 1, i + ACCEL_WINDOW);
			double dt = samples.get(hi).t - samples.get(lo).t;
			double a = dt > 1e-6 ? (samples.get(hi).vel - samples.get(lo).vel) / dt : 0.0;

			double sg = Math.signum(s.vel);
			s00 += sg * sg;
			s01 += sg * s.vel;
			s02 += sg * a;
			s11 += s.vel * s.vel;
			s12 += s.vel * a;
			s22 += a * a;
			b0 += sg * s.volts;
			b1 += s.vel * s.volts;
			b2 += a * s.volts;
		}

		return solve3(s00, s01, s02, s11, s12, s22, b0, b1, b2);
	}

	/** Whether a segment drives the mechanism (vs. settle/coast at 0 V). */
	private static boolean isPowered(Seg s) {
		switch (s) {
			case QS_FWD:
			case QS_REV:
			case DYN_FWD:
			case DYN_REV:
				return true;
			default:
				return false;
		}
	}

	/** Solve the symmetric 3×3 normal equations with Gaussian elimination + partial pivoting. */
	private static double[] solve3(
			double a00, double a01, double a02, double a11, double a12, double a22, double b0, double b1, double b2) {
		double[][] m = {{a00, a01, a02, b0}, {a01, a11, a12, b1}, {a02, a12, a22, b2}};
		for (int col = 0; col < 3; col++) {
			int pivot = col;
			for (int r = col + 1; r < 3; r++) {
				if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) {
					pivot = r;
				}
			}
			if (pivot != col) {
				double[] tmp = m[pivot];
				m[pivot] = m[col];
				m[col] = tmp;
			}
			double d = m[col][col];
			if (Math.abs(d) < 1e-12) {
				return new double[] {0.0, 0.0, 0.0};
			}
			for (int c = col; c < 4; c++) {
				m[col][c] /= d;
			}
			for (int r = 0; r < 3; r++) {
				if (r == col) {
					continue;
				}
				double f = m[r][col];
				for (int c = col; c < 4; c++) {
					m[r][c] -= f * m[col][c];
				}
			}
		}
		return new double[] {m[0][3], m[1][3], m[2][3]};
	}

	private void writeCsv() {
		try {
			File dir = new File("/sdcard/synapse");
			if (!dir.exists() && !dir.mkdirs()) {
				orchestrator.warn("sysid: could not create " + dir.getAbsolutePath());
				return;
			}
			File f = new File(dir, "sysid_" + mechanismName() + "_" + System.currentTimeMillis() + ".csv");
			try (FileWriter w = new FileWriter(f)) {
				w.write("t,volts,pos,vel\n");
				for (Sample s : samples) {
					w.write(String.format(Locale.US, "%.4f,%.4f,%.4f,%.4f\n", s.t, s.volts, s.pos, s.vel));
				}
			}
			csvPath = f.getAbsolutePath();
		} catch (IOException e) {
			orchestrator.warn("sysid csv write failed: " + e.getMessage());
		}
	}

	/** First positive reading on the bus, or 12.0 if none. */
	protected double readBatteryVolts() {
		try {
			for (VoltageSensor sensor : safeMap.raw().getAll(VoltageSensor.class)) {
				double volts = sensor.getVoltage();
				if (volts > 0.0) {
					return volts;
				}
			}
		} catch (Exception e) {
			orchestrator.warn("sysid battery read failed: " + e.getMessage());
		}
		return 12.0;
	}
}
