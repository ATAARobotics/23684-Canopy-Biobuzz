package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Range-derived shooter lookup table: turret range (cm) → flywheel RPM and hood servo position.
 *
 * <p>Replaces the former linear regressions (RPM and hood position vs. range). Entries are the
 * medians of the 26 {@code MainRegression} samples, grouped into 20 cm range bins and rounded to
 * the bin's median range; the values are then held non-decreasing with range, matching the old
 * regressions' shape in the sampled band. Note there are no samples between 137 and 167 cm, so
 * that segment is a straight interpolation across the gap. Outside the table the end values are
 * held (no extrapolation): below the first breakpoint the close-range shot is used, above the
 * last the farthest sampled shot.
 */
@Configurable
public class ShooterConfig {

	// Turret range, cm. The RPM and hood arrays below are in the same order.
	private static final double[] RANGE_CM = {70.0, 90.0, 115.0, 130.0, 170.0, 185.0, 225.0};

	private static final double[] RPM = {3050.0, 3050.0, 3150.0, 3200.0, 3575.0, 3700.0, 3700.0};

	private static final double[] HOOD = {0.00, 0.10, 0.18, 0.18, 0.40, 0.50, 0.50};

	private ShooterConfig() {}

	/** Flywheel RPM for a turret range in cm, linearly interpolated between breakpoints. */
	public static double rpmAt(double rangeCm) {
		return interpolate(rangeCm, RPM);
	}

	/** Hood servo position (0-1) for a turret range in cm, linearly interpolated. */
	public static double hoodAt(double rangeCm) {
		return interpolate(rangeCm, HOOD);
	}

	// Same scheme as TurretConfig.interpolate: linear between breakpoints, end values held outside.
	private static double interpolate(double rangeCm, double[] values) {
		if (rangeCm <= RANGE_CM[0]) {
			return values[0];
		}
		if (rangeCm >= RANGE_CM[RANGE_CM.length - 1]) {
			return values[values.length - 1];
		}
		for (int i = 0; i < RANGE_CM.length - 1; i++) {
			if (rangeCm <= RANGE_CM[i + 1]) {
				double t = (rangeCm - RANGE_CM[i]) / (RANGE_CM[i + 1] - RANGE_CM[i]);
				return values[i] + t * (values[i + 1] - values[i]);
			}
		}
		return values[values.length - 1];
	}
}
