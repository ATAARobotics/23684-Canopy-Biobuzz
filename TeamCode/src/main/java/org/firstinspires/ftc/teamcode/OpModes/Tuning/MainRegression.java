package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.aaravlabs.safepedropathing.math.Pose;
import com.bylazar.configurables.annotations.Configurable;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;
import org.firstinspires.ftc.teamcode.OpModes.TeleOp.MainTeleOp;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.ClusterTarget;

/**
 * Regression data collection. Starts exactly like TeleOp — {@link MainTeleOp} init gives it the
 * same drive, intake, elevator, gate, kicker, flower chopper, RGB, Pedro localization, turret and
 * vision — then pins the two shooter variables to live manual values instead of TeleOp's
 * range-derived ones, so a shot can be tuned at a known pose and recorded.
 *
 * <p>Live configuration (all robot-side, no redeploy):
 *
 * <ul>
 *   <li>Shooter RPM: {@code targetRPM}. Tap g1 dpad up/down for ±25 RPM (hold past ~0.4 s to ramp
 *       at 400 RPM/s), or edit it in Panels. Published on {@code shooter/requestedRPM} with
 *       {@code shooter/autoTarget} forced off, so TeleOp's g2 right-trigger auto target cannot
 *       override the tuned value.
 *   <li>Hood: {@code hoodPosition} (servo units, 0-1). Tap g2 dpad up/down for ±{@link Hood#STEP}
 *       (hold to ramp), or edit it in Panels. Latched through {@link Hood#setPowerOverride} — the
 *       Hood's periodic range-derived angle respects that override ({@code Hood.updateAngle}), and
 *       g2 dpad up/down remain the hood buttons rather than stepping twice.
 * </ul>
 *
 * <p>Recording: tap g1 right bumper to append one sample to the run's CSV. A sample captures the
 * pose (x/y/heading), the localization distance to the alliance cell and the turret's own
 * {@code turret/Range}, turret angle/goal/error, the shooter RPMs actually commanded vs. measured,
 * the hood position, and the best vision cluster (resolved + raw geometry, confidence, staleness)
 * — plus cluster counts, so samples taken with no usable target are still usable rows. The file is
 * flushed after every sample, so stopping the OpMode mid-session loses nothing.
 *
 * <p>CSV (one new file per run, same folder as the SysId CSVs):
 * {@code /sdcard/synapse/regression_<alliance>_<millis>.csv}. Units: pose/cell/vision distances in
 * inches (Pedro field frame), {@code turret_range_cm} in cm as published by the turret,
 * {@code turret_range_in} the same value converted.
 *
 * <p>Note the shape of a run: drive somewhere, get the turret settled on the cell, dial in RPM +
 * hood until shots land, tap record, repeat. The recorded {@code shooter_requested_rpm} /
 * {@code hood_position} are the values the regression is fit against, so don't change them between
 * the shot and the tap. Press g1 share as usual to release the match gate before anything moves.
 *
 * <p>The two statics persist for the power session (Panels statics outlive an OpMode), so a second
 * run starts from the last tuned values rather than the defaults.
 */
@Configurable
public abstract class MainRegression extends MainTeleOp {

	// Live-tuned shooter setpoint, RPM. Read and re-published every loop, so Panels edits and
	// gamepad steps land on the same tick.
	public static double targetRPM = Shooter.DEFAULT_REQUESTED_RPM;
	// Live-tuned hood servo position, 0-1. Same servo units Hood.moveTo()/dpad steps use.
	public static double hoodPosition = 0.20;

	private static final double RPM_STEP = 25.0;
	private static final double RPM_RAMP_PER_SEC = 400.0;
	private static final double RPM_MIN = 0.0;
	private static final double RPM_MAX = 4500.0;
	private static final double HOOD_RAMP_PER_SEC = 0.25;
	private static final long RAMP_DELAY_NANOS = 400_000_000L;

	private static final String CSV_HEADER = "sample,timestamp_ms,elapsed_s,alliance,"
			+ "robot_x_in,robot_y_in,robot_heading_deg,robot_heading_rad,"
			+ "cell_name,cell_distance_in,turret_range_cm,turret_range_in,"
			+ "turret_angle_deg,turret_goal_deg,turret_error_deg,turret_source,turret_target,"
			+ "vision_has_target,vision_cluster_count,vision_usable_count,"
			+ "vision_best_name,vision_percent_found,vision_tags_visible,vision_tags_total,"
			+ "vision_alliance_match,vision_stale,vision_age_ms,vision_confidence,"
			+ "vision_resolved_range_in,vision_resolved_horizontal_in,vision_resolved_x_in,"
			+ "vision_resolved_y_in,vision_resolved_z_in,vision_resolved_bearing_deg,"
			+ "vision_resolved_elevation_deg,vision_resolved_azimuth_deg,vision_resolved_off_axis_deg,"
			+ "vision_raw_range_in,vision_raw_bearing_deg,vision_raw_elevation_deg,"
			+ "vision_raw_x_in,vision_raw_y_in,vision_raw_z_in,vision_raw_yaw_deg,"
			+ "vision_raw_pitch_deg,vision_raw_roll_deg,"
			+ "shooter_requested_rpm,shooter_target_rpm,shooter_current_rpm,shooter_at_rpm,"
			+ "shooter_auto_target,hood_position";

	private final ButtonRamp rpmUp = new ButtonRamp();
	private final ButtonRamp rpmDown = new ButtonRamp();
	private final ButtonRamp hoodUp = new ButtonRamp();
	private final ButtonRamp hoodDown = new ButtonRamp();
	private boolean prevRecord;

	// Last values pushed to the subsystems. NaN until first push, so init always publishes.
	private double appliedRPM = Double.NaN;
	private double appliedHood = Double.NaN;

	private FileWriter csv;
	private String csvPath;
	private String csvError;
	private long initNanos;
	private long lastLoopNanos;
	private long lastRecordNanos;
	private int sampleCount;

	@Override
	protected void onSafeInit() {
		// Same init as TeleOp: every subsystem, same starting pose handling, same defaults.
		super.onSafeInit();

		initNanos = System.nanoTime();
		lastLoopNanos = initNanos;
		// Latch the manual shooter/hood values before the first loop. The Hood override is what
		// stops its periodic range-derived move from fighting the tuned position.
		appliedRPM = Double.NaN;
		appliedHood = Double.NaN;
		applyLiveConfig();
		openCsv();
	}

	@Override
	protected void onSafeLoop() {
		long now = System.nanoTime();
		double dtSec = clamp((now - lastLoopNanos) * 1e-9, 0.0, 0.1);
		lastLoopNanos = now;

		handleGamepad(now, dtSec);
		applyLiveConfig();
		publishRegressionTelemetry(now);

		// TeleOp telemetry (and its single telemetry.update()) last, so the regression lines above
		// stay at the top of the driver-station screen.
		super.onSafeLoop();
	}

	@Override
	protected void onSafeStop() {
		closeCsv();
		// MainTeleOp.onSafeStop closes the Engram recording super.onSafeInit started;
		// without this the .engram file never gets its clean-stop record.
		super.onSafeStop();
	}

	// ── live configuration ──────────────────────────────────────────────────────

	private void handleGamepad(long nowNanos, double dtSec) {
		targetRPM += rpmUp.update(gamepad1.dpad_up, nowNanos, dtSec, RPM_STEP, RPM_RAMP_PER_SEC);
		targetRPM -= rpmDown.update(gamepad1.dpad_down, nowNanos, dtSec, RPM_STEP, RPM_RAMP_PER_SEC);
		hoodPosition += hoodUp.update(gamepad2.dpad_up, nowNanos, dtSec, Hood.STEP, HOOD_RAMP_PER_SEC);
		hoodPosition -= hoodDown.update(gamepad2.dpad_down, nowNanos, dtSec, Hood.STEP, HOOD_RAMP_PER_SEC);

		boolean record = gamepad1.right_bumper;
		if (record && !prevRecord) {
			captureSample(nowNanos);
		}
		prevRecord = record;
	}

	/** Push the (possibly Panels-/gamepad-edited) statics to the subsystems, only when they change. */
	private void applyLiveConfig() {
		targetRPM = clamp(targetRPM, RPM_MIN, RPM_MAX);
		hoodPosition = clamp(hoodPosition, 0.0, 1.0);

		if (Double.isNaN(appliedRPM) || targetRPM != appliedRPM) {
			orchestrator.publish("shooter/requestedRPM", targetRPM);
			orchestrator.publish("shooter/autoTarget", false);
			appliedRPM = targetRPM;
		} else if (Boolean.TRUE.equals(
				orchestrator.getLatestValue("shooter/autoTarget", Boolean.class).orElse(false))) {
			// g2 right trigger (TeleOp's auto-target hold) tried to re-enable the derived RPM.
			orchestrator.publish("shooter/autoTarget", false);
		}

		if (Double.isNaN(appliedHood) || hoodPosition != appliedHood) {
			hood.setPowerOverride(hoodPosition);
			appliedHood = hoodPosition;
		}
	}

	// ── sample recording ────────────────────────────────────────────────────────

	private void captureSample(long nowNanos) {
		if (csv == null) {
			orchestrator.warn("regression: no CSV open (" + csvError + "), sample dropped");
			return;
		}
		try {
			csv.write(buildSampleRow(nowNanos));
			csv.write("\n");
			csv.flush();
			sampleCount++;
			lastRecordNanos = nowNanos;
		} catch (IOException e) {
			csvError = e.getMessage();
			orchestrator.warn("regression csv write failed: " + e.getMessage());
		}
	}

	private String buildSampleRow(long nowNanos) {
		Pose pose = pedro.getPose();
		double x = pose.x();
		double y = pose.y();
		double headingRad = pose.heading();

		// Same cell the turret aims at: alliance cell for the field half the robot is on.
		boolean scoringHalf = y > TurretConfig.halfSplitY;
		FieldMap.Cluster cell = FieldMap.forCell(getTeam().isBlue(), scoringHalf);
		double cellDistanceIn = cell.horizontalDistanceFrom(x, y);
		double turretRangeCm = topicDouble("turret/Range");

		ClusterTarget best = vision.getBest();
		List<ClusterTarget> targets = vision.getTargets();
		int usable = 0;
		for (ClusterTarget target : targets) {
			if (target.usable()) {
				usable++;
			}
		}

		StringBuilder row = new StringBuilder(512);
		row.append(sampleCount + 1);
		row.append(',').append(System.currentTimeMillis());
		row.append(',').append(num((nowNanos - initNanos) * 1e-9));
		row.append(',').append(getTeam().allianceLetter());

		row.append(',').append(num(x));
		row.append(',').append(num(y));
		row.append(',').append(num(Math.toDegrees(headingRad)));
		row.append(',').append(num(headingRad));

		row.append(',').append(csvField(cell.name));
		row.append(',').append(num(cellDistanceIn));
		row.append(',').append(num(turretRangeCm));
		row.append(',').append(num(Double.isNaN(turretRangeCm) ? Double.NaN : turretRangeCm / 2.54));

		row.append(',').append(num(topicDouble("turret/angle")));
		row.append(',').append(num(topicDouble("turret/goal")));
		row.append(',').append(num(topicDouble("turret/error")));
		row.append(',').append(csvField(topicString("turret/source")));
		row.append(',').append(csvField(topicString("turret/targetName")));

		row.append(',').append(best != null);
		row.append(',').append(targets.size());
		row.append(',').append(usable);
		if (best == null) {
			// 26 blank fields: best name .. raw roll. Counts/has_target above still describe the frame.
			for (int i = 0; i < 26; i++) {
				row.append(',');
			}
		} else {
			row.append(',').append(csvField(best.name));
			row.append(',').append(best.percentClusterFound);
			row.append(',').append(best.tagsVisible);
			row.append(',').append(best.tagsTotal);
			row.append(',').append(best.allianceMatch);
			row.append(',').append(best.stale);
			row.append(',').append(num(best.ageMs));
			row.append(',').append(best.confidence().label());
			row.append(',').append(num(best.resolved.range));
			row.append(',').append(num(best.resolved.horizontalDistance));
			row.append(',').append(num(best.resolved.x));
			row.append(',').append(num(best.resolved.y));
			row.append(',').append(num(best.resolved.z));
			row.append(',').append(num(best.resolved.bearing));
			row.append(',').append(num(best.resolved.elevation));
			row.append(',').append(num(best.resolved.azimuth));
			row.append(',').append(num(best.resolved.offAxis));
			row.append(',').append(num(best.rawRange));
			row.append(',').append(num(best.rawBearing));
			row.append(',').append(num(best.rawElevation));
			row.append(',').append(num(best.rawX));
			row.append(',').append(num(best.rawY));
			row.append(',').append(num(best.rawZ));
			row.append(',').append(num(best.rawYaw));
			row.append(',').append(num(best.rawPitch));
			row.append(',').append(num(best.rawRoll));
		}

		row.append(',').append(num(targetRPM));
		row.append(',').append(num(topicDouble("shooter/targetRPM")));
		row.append(',').append(num(topicDouble("shooter/currentRPM")));
		row.append(',').append(topicBool("shooter/atRPM"));
		row.append(',').append(topicBool("shooter/autoTarget"));
		row.append(',').append(num(hoodPosition));
		return row.toString();
	}

	private void publishRegressionTelemetry(long nowNanos) {
		telemetry.addData(
				"REGRESSION",
				csvError != null
						? "FILE ERROR: " + csvError
						: csvPath + "  (" + sampleCount + " samples)");
		boolean justRecorded = sampleCount > 0 && nowNanos - lastRecordNanos < 1_000_000_000L;
		telemetry.addData("Record", justRecorded ? "RECORDED #" + sampleCount : "g1 right bumper = record sample");
		telemetry.addData(
				"Tuned",
				String.format(
						Locale.US, "RPM %.0f (g1 dpad up/down)   hood %.2f (g2 dpad up/down)", targetRPM, hoodPosition));

		Pose pose = pedro.getPose();
		FieldMap.Cluster cell = FieldMap.forCell(getTeam().isBlue(), pose.y() > TurretConfig.halfSplitY);
		ClusterTarget best = vision.getBest();
		telemetry.addData(
				"Pose/Dist",
				String.format(
						Locale.US,
						"x %.1f y %.1f h %+.1f°  %s %.1f in  turret %.0f cm  vision %s",
						pose.x(),
						pose.y(),
						Math.toDegrees(pose.heading()),
						cell.name,
						cell.horizontalDistanceFrom(pose.x(), pose.y()),
						topicDouble("turret/Range"),
						best == null
								? "none"
								: String.format(
										Locale.US,
										"%.1f in brg %+.1f°",
										best.resolved.horizontalDistance,
										best.resolved.bearing)));
	}

	// ── CSV file ────────────────────────────────────────────────────────────────

	private void openCsv() {
		try {
			// Same folder the SysId CSVs land in, so retrieval (adb pull /sdcard/synapse) is familiar.
			File dir = new File("/sdcard/synapse");
			if (!dir.exists() && !dir.mkdirs()) {
				csvError = "could not create " + dir.getAbsolutePath();
				orchestrator.warn("regression: " + csvError);
				return;
			}
			File file = new File(
					dir, "regression_"
							+ getTeam().allianceLetter()
							+ "_"
							+ System.currentTimeMillis()
							+ ".csv");
			csv = new FileWriter(file);
			csv.write(CSV_HEADER);
			csv.write("\n");
			csv.flush();
			csvPath = file.getAbsolutePath();
		} catch (IOException e) {
			csvError = e.getMessage();
			orchestrator.warn("regression csv open failed: " + e.getMessage());
		}
	}

	private void closeCsv() {
		if (csv != null) {
			try {
				csv.close();
			} catch (IOException e) {
				orchestrator.warn("regression csv close failed: " + e.getMessage());
			}
			csv = null;
		}
	}

	// ── helpers ─────────────────────────────────────────────────────────────────

	private double topicDouble(String topic) {
		return orchestrator.getLatestValue(topic, Double.class).orElse(Double.NaN);
	}

	private boolean topicBool(String topic) {
		return orchestrator.getLatestValue(topic, Boolean.class).orElse(false);
	}

	private String topicString(String topic) {
		return orchestrator.getLatestValue(topic, String.class).orElse("");
	}

	/** CSV number, empty when unknown (NaN), so missing vision/turret data stays a blank cell. */
	private static String num(double value) {
		return Double.isNaN(value) ? "" : String.format(Locale.US, "%.3f", value);
	}

	/** Quote a string field when needed (target names contain commas/spaces). */
	private static String csvField(String value) {
		if (value == null || value.isEmpty()) {
			return "";
		}
		if (value.contains(",") || value.contains("\"") || value.contains("\n")) {
			return "\"" + value.replace("\"", "\"\"") + "\"";
		}
		return value;
	}

	private static double clamp(double value, double min, double max) {
		return Math.max(min, Math.min(value, max));
	}

	/**
	 * One tuning button: a step on the rising edge, then a continuous ramp while held past {@link
	 * #RAMP_DELAY_NANOS}. Returns this frame's (unsigned) delta; direction is the caller's.
	 */
	private static final class ButtonRamp {
		private boolean prevHeld;
		private long heldSinceNanos;

		double update(boolean held, long nowNanos, double dtSec, double step, double ratePerSec) {
			double delta = 0.0;
			if (held && !prevHeld) {
				heldSinceNanos = nowNanos;
				delta = step;
			} else if (held && nowNanos - heldSinceNanos > RAMP_DELAY_NANOS) {
				delta = ratePerSec * dtSec;
			}
			prevHeld = held;
			return delta;
		}
	}
}
