package org.firstinspires.ftc.teamcode.Subsystems.Vision;

import com.aaravlabs.engram.recorder.ValueCodec;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Locale;

/**
 * Engram codec for the values {@link AprilTagVision} publishes: a single {@link ClusterTarget}
 * on {@code vision/best} and a {@code List<ClusterTarget>} on {@code vision/targets}. Neither has
 * a built-in Engram mapping, so without this codec they record as empty bytes.
 *
 * <p>Format (UTF-8 text; the replay tool shows custom bytes as base64, so this is the decoding
 * key): one target is comma-separated fields in this order —
 * {@code name,percentFound,tagsVisible,tagsTotal,allianceMatch,scorable,stale,ageMs,acquisitionNanos,}
 * {@code rawX,rawY,rawZ,rawYaw,rawPitch,rawRoll,rawRange,rawBearing,rawElevation,}
 * {@code resolvedX,resolvedY,resolvedZ,range,bearing,elevation,horizontalDistance,azimuth,offAxis}
 * — booleans as {@code 0}/{@code 1}, doubles at 2 decimal places, {@code ageMs} at 0. A list is
 * its targets joined with {@code ;}; an empty list encodes to zero bytes.
 */
public final class ClusterTargetCodec implements ValueCodec {

	@Override
	public boolean supports(Class<?> type) {
		return ClusterTarget.class.isAssignableFrom(type) || List.class.isAssignableFrom(type);
	}

	@Override
	public void encode(Object value, ByteArrayOutputStream out) throws IOException {
		StringBuilder text = new StringBuilder();
		if (value instanceof ClusterTarget) {
			append(text, (ClusterTarget) value);
		} else if (value instanceof List) {
			boolean first = true;
			for (Object element : (List<?>) value) {
				if (element instanceof ClusterTarget) {
					if (!first) {
						text.append(';');
					}
					append(text, (ClusterTarget) element);
					first = false;
				}
			}
		}
		out.write(text.toString().getBytes(StandardCharsets.UTF_8));
	}

	private static void append(StringBuilder text, ClusterTarget target) {
		TargetingMath.ResolvedPoint resolved = target.resolved;
		text.append(String.format(
				Locale.US,
				"%s,%d,%d,%d,%d,%d,%d,%.0f,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
				safeName(target.name),
				target.percentClusterFound,
				target.tagsVisible,
				target.tagsTotal,
				target.allianceMatch
						? 1
						: 0,
				target.scorable
						? 1
						: 0,
				target.stale
						? 1
						: 0,
				target.ageMs,
				target.acquisitionNanos,
				target.rawX,
				target.rawY,
				target.rawZ,
				target.rawYaw,
				target.rawPitch,
				target.rawRoll,
				target.rawRange,
				target.rawBearing,
				target.rawElevation,
				resolved == null
						? 0.0
						: resolved.x,
				resolved == null
						? 0.0
						: resolved.y,
				resolved == null
						? 0.0
						: resolved.z,
				resolved == null
						? 0.0
						: resolved.range,
				resolved == null
						? 0.0
						: resolved.bearing,
				resolved == null
						? 0.0
						: resolved.elevation,
				resolved == null
						? 0.0
						: resolved.horizontalDistance,
				resolved == null
						? 0.0
						: resolved.azimuth,
				resolved == null
						? 0.0
						: resolved.offAxis));
	}

	// Cluster names come from the SDK database and hold no separators today, but a stray comma
	// would shift every later field, so strip the two separators defensively.
	private static String safeName(String name) {
		return name == null ? "" : name.replace(',', ' ').replace(';', ' ');
	}
}
