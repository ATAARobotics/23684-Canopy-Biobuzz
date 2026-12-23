package org.firstinspires.ftc.teamcode.Utils;

import android.content.Context;
import com.aaravlabs.engram.recorder.EngramSession;
import com.aaravlabs.engram.recorder.OutputLocation;
import com.aaravlabs.engram.recorder.RecorderConfig;
import com.aaravlabs.engram.recorder.RecorderLog;
import com.aaravlabs.engram.recorder.RetentionPolicy;
import com.aaravlabs.engram.recorder.web.EngramWebServer;
import com.aaravlabs.synapse.Orchestrator;
import java.io.IOException;
import org.firstinspires.ftc.ftccommon.external.OnCreate;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.ClusterTargetCodec;

/**
 * The one place that decides how Engram recording is configured for this robot, shared by
 * TeleOp and Auto so a run records the same way in both. Recordings are {@code .engram} files
 * written to {@code /sdcard/FIRST/engram} on the Robot Controller; read them back on a laptop
 * with the engram CLI (see {@code doc/ENGRAM.md}).
 */
public final class EngramSupport {

	// Retention: Engram prunes the oldest recordings before a new one starts (and again after
	// it closes) until the directory holds at most this many bytes and this many files, always
	// keeping at least the newest few. The recording being written is never a prune candidate.
	// 0 on a limit means no limit of that kind.
	public static final long RETENTION_MAX_BYTES = 256L * 1024 * 1024;
	public static final int RETENTION_MAX_RECORDINGS = 20;
	public static final int RETENTION_MIN_RETAINED = 1;

	private EngramSupport() {}

	/**
	 * Starts the Engram web server at Robot Controller app launch, before any OpMode runs, so
	 * stored recordings are browsable at {@code http://<robot>:36472/} as soon as the RC app is
	 * up. The FTC runtime invokes {@code @OnCreate} methods when the RC activity is created
	 * (the same mechanism Panels uses). {@link #start} later reuses this process-wide instance
	 * and marks the in-progress file live; remove this method to go back to starting the server
	 * lazily on the first recorded OpMode.
	 */
	@OnCreate
	public static void startWebServerOnLaunch(Context context) {
		try {
			EngramWebServer.ensureStarted(
					OutputLocation.resolve(context).directory(),
					RecorderConfig.DEFAULT_WEB_SERVER_PORT,
					RecorderLog.stderr());
		} catch (Throwable t) {
			// Housekeeping only: a web server that cannot start must never
			// keep the Robot Controller app from coming up.
			System.err.println("[engram] web server did not start on launch: " + t);
		}
	}

	/**
	 * Starts a recording session for {@code opMode} against its live {@code orchestrator}.
	 * Registers the codecs for values with no built-in Engram mapping ({@link ClusterTargetCodec}
	 * covers everything {@code AprilTagVision} publishes) and applies the retention limits
	 * above.
	 *
	 * @throws IOException if the recording file cannot be created; callers should degrade to
	 * 		no recording rather than let this fail OpMode init
	 */
	public static EngramSession start(Object opMode, Orchestrator orchestrator) throws IOException {
		RecorderConfig config = RecorderConfig.builder()
				.withCodec(new ClusterTargetCodec())
				.withLog(RecorderLog.stderr())
				.withRetention(RetentionPolicy.of(RETENTION_MAX_BYTES, RETENTION_MAX_RECORDINGS, RETENTION_MIN_RETAINED))
				.build();
		return EngramSession.start(opMode, orchestrator, config);
	}
}
