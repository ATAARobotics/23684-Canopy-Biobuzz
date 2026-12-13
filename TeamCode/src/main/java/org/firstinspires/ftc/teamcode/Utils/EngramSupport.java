package org.firstinspires.ftc.teamcode.Utils;

import com.aaravlabs.engram.recorder.EngramSession;
import com.aaravlabs.engram.recorder.OutputLocation;
import com.aaravlabs.engram.recorder.RecorderConfig;
import com.aaravlabs.engram.recorder.RecorderLog;
import com.aaravlabs.synapse.Orchestrator;
import java.io.File;
import java.io.IOException;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.ClusterTargetCodec;

/**
 * The one place that decides how Engram recording is configured for this robot, shared by
 * TeleOp and Auto so a run records the same way in both. Recordings are {@code .engram} files
 * written to {@code /sdcard/FIRST/engram} on the Robot Controller; read them back on a laptop
 * with the engram-replay tool (see {@code doc/ENGRAM.md}).
 */
public final class EngramSupport {

	// Retention: prune the oldest recordings before a new one starts until the directory holds
	// at most this many bytes and this many files, always keeping at least the newest few.
	// 0 on a limit means no limit of that kind. This mirrors Engram's own RetentionPolicy,
	// which is not in the published 0.1.0 yet; swap pruneOldRecordings for
	// RecorderConfig.Builder.withRetention when a newer engram-recorder ships.
	public static final long RETENTION_MAX_BYTES = 256L * 1024 * 1024;
	public static final int RETENTION_MAX_RECORDINGS = 20;
	public static final int RETENTION_MIN_RETAINED = 1;

	private EngramSupport() {}

	/**
	 * Starts a recording session for {@code opMode} against its live {@code orchestrator}.
	 * Registers the codecs for values with no built-in Engram mapping ({@link ClusterTargetCodec}
	 * covers everything {@code AprilTagVision} publishes) and prunes old recordings first.
	 *
	 * @throws IOException if the recording file cannot be created; callers should degrade to
	 * 		no recording rather than let this fail OpMode init
	 */
	public static EngramSession start(Object opMode, Orchestrator orchestrator) throws IOException {
		pruneOldRecordings(opMode);
		RecorderConfig config = RecorderConfig.builder()
				.withCodec(new ClusterTargetCodec())
				.withLog(RecorderLog.stderr())
				.build();
		return EngramSession.start(opMode, orchestrator, config);
	}

	/**
	 * Deletes oldest {@code .engram} / {@code .engram.gz} files in the directory Engram will
	 * write to, until both retention limits hold. Runs before the new recording file exists, so
	 * the live recording can never be a prune candidate. Housekeeping only: any failure is
	 * swallowed so pruning can never keep a recording (or the OpMode) from starting.
	 */
	private static void pruneOldRecordings(Object opMode) {
		try {
			File directory = OutputLocation.resolve(opMode).directory();
			File[] recordings =
					directory.listFiles((dir, name) -> name.endsWith(".engram") || name.endsWith(".engram.gz"));
			if (recordings == null || recordings.length == 0) {
				return;
			}
			Arrays.sort(recordings, (a, b) -> Long.compare(a.lastModified(), b.lastModified()));

			long totalBytes = 0;
			for (File recording : recordings) {
				totalBytes += recording.length();
			}
			int index = 0;
			while (index < recordings.length
					&& recordings.length - index > RETENTION_MIN_RETAINED
					&& ((RETENTION_MAX_BYTES > 0 && totalBytes > RETENTION_MAX_BYTES)
							|| (RETENTION_MAX_RECORDINGS > 0 && recordings.length - index > RETENTION_MAX_RECORDINGS))) {
				File oldest = recordings[index];
				if (!oldest.delete()) {
					return;
				}
				totalBytes -= oldest.length();
				index++;
			}
		} catch (Exception e) {
			// Retention is best-effort housekeeping; a full directory is Engram's problem to
			// report via stats(), not a reason to fail OpMode init here.
		}
	}
}
