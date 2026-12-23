package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Range-derived shooter lookup table: turret range (cm) → flywheel RPM and hood servo position.
 *
 * <p>Replaces the former linear regressions (RPM and hood position vs. range). Entries are the
 * medians of the 26 {@code MainRegression} samples, grouped into 20 cm range bins and rounded to
 * the bin's median range; the values are then held non-decreasing with range, matching the old
 * regressions' shape in the sampled band. One later tuned breakpoint sits at 46.6 in (118.4 cm):
 * 3300 RPM, hood 0.20. It is a local peak above its neighbours, so the table is not monotonic
 * there. Note there are no samples between 137 and 167 cm, so that segment is a straight
 * interpolation across the gap.
 *
 * <p>Outside the table the nearest end segment's slope is extrapolated, clamped to the former
 * regression bands (RPM 3000–4500, hood 0–1), instead of holding the end values. With the
 * current table this is mostly a no-op in practice: the first RPM segment and both last
 * segments are flat, and the extrapolated hood below 70 cm clamps to 0. A NaN range (no valid
 * pose) returns the first entry, matching the 0.0 sentinel callers use for a missing range.
 */
@Configurable
public class ShooterConfig {

	// Turret range, cm. The RPM and hood arrays below are in the same order.
	private static final double[] RANGE_CM = {70.0, 90.0, 115.0, 118.4, 130.0, 170.0, 185.0, 225.0};

	private static final double[] RPM = {3050.0, 3050.0, 3150.0, 3300.0, 3200.0, 3575.0, 3700.0, 3700.0};

	private static final double[] HOOD = {0.00, 0.10, 0.18, 0.20, 0.18, 0.40, 0.50, 0.50};

	// Clamps for extrapolated values outside the table: the former regression bands.
	private static final double MIN_RPM = 3000.0;
	private static final double MAX_RPM = 4500.0;
	private static final double MIN_HOOD = 0.0;
	private static final double MAX_HOOD = 1.0;

	private ShooterConfig() {}

	/** Flywheel RPM for a turret range in cm, linearly interpolated between breakpoints. */
	public static double rpmAt(double rangeCm) {
		return interpolate(rangeCm, RPM, MIN_RPM, MAX_RPM);
	}

	/** Hood servo position (0-1) for a turret range in cm, linearly interpolated. */
	public static double hoodAt(double rangeCm) {
		return interpolate(rangeCm, HOOD, MIN_HOOD, MAX_HOOD);
	}

	// Linear between breakpoints. Outside, the nearest end segment is extrapolated and clamped
	// to [minValue, maxValue]; NaN returns the first entry.
	private static double interpolate(double rangeCm, double[] values, double minValue, double maxValue) {
		if (Double.isNaN(rangeCm)) {
			return values[0];
		}
		if (rangeCm <= RANGE_CM[0]) {
			return extrapolate(rangeCm, 0, values, minValue, maxValue);
		}
		int lastSegment = RANGE_CM.length - 2;
		if (rangeCm >= RANGE_CM[lastSegment + 1]) {
			return extrapolate(rangeCm, lastSegment, values, minValue, maxValue);
		}
		for (int i = 0; i <= lastSegment; i++) {
			if (rangeCm <= RANGE_CM[i + 1]) {
				double t = (rangeCm - RANGE_CM[i]) / (RANGE_CM[i + 1] - RANGE_CM[i]);
				return values[i] + t * (values[i + 1] - values[i]);
			}
		}
		return values[values.length - 1];
	}

	// Extend segment {@code segment}'s slope to {@code rangeCm}, clamped to the band. A flat
	// segment extrapolates to its own value (this also keeps ±infinity from producing 0 * ∞).
	private static double extrapolate(double rangeCm, int segment, double[] values, double minValue, double maxValue) {
		double delta = values[segment + 1] - values[segment];
		if (delta == 0.0) {
			return values[segment];
		}
		double t = (rangeCm - RANGE_CM[segment]) / (RANGE_CM[segment + 1] - RANGE_CM[segment]);
		return Math.clamp(values[segment] + t * delta, minValue, maxValue);
	}
}
