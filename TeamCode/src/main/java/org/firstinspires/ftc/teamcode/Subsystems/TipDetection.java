package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Config.TipDetectionConfig;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.ClusterTarget;

/**
 * Publishes which way the HIVE tipped, {@link TipDirection#AUDIENCE} or {@link TipDirection#SCORING}, on
 * {@value #DIRECTION_TOPIC}. Publishing is latched: nothing is published until a tip is confirmed, the last
 * value then stays on the topic, and {@code getLatestValue} reporting empty means no tip has been seen yet.
 *
 * <p>Event-driven: subscribes to AprilTagVision's {@value #TARGETS_TOPIC} instead of polling. A tip is
 * confirmed when a usable cluster of our own alliance (see {@link ClusterTarget#usable()}) is on the same
 * half as the robot and stays visible for {@code TipDetectionConfig.confirmMs}. Which half the robot is on
 * comes from the field pose Y against the cluster anchors, not the 70.5 midline: below the audience anchor Y
 * is audience, above the mirrored scoring anchor Y is scoring, and between the anchors is a dead zone where
 * every tag is ignored and the last side and direction are kept. Clusters on the other half are ignored, so
 * a lone off-side sighting neither updates the side nor publishes.
 */
public class TipDetection extends Node {

	/** Which way the hive tipped. {@code UNKNOWN} is the pre-detection state and is never published. */
	public enum TipDirection {
		AUDIENCE,
		SCORING,
		UNKNOWN
	}

	/** Topic AprilTagVision publishes its resolved clusters on. */
	public static final String TARGETS_TOPIC = "vision/targets";

	/** Topic the confirmed tip direction is published on. */
	public static final String DIRECTION_TOPIC = "tipDetection/direction";

	private final Follower follower;

	// Written in onTargets (the vision poll thread), read from the OpMode loop for telemetry and getters.
	private volatile TipDirection direction = TipDirection.UNKNOWN;
	private volatile TipDirection robotSide = TipDirection.UNKNOWN;
	private volatile String visibleCluster = "—";
	private volatile double poseY = Double.NaN;

	// Confirmation window state. Written inside onTargets (which vision publishes sequentially), read by
	// publishTelemetry on the OpMode loop thread.
	private volatile TipDirection candidate = TipDirection.UNKNOWN;
	private volatile long candidateSinceNanos;

	public TipDetection(Orchestrator orchestrator, Follower follower) {
		super(orchestrator);
		this.follower = follower;
		// Declare the typed topic up front. Nothing is published yet: an empty latest value is how
		// subscribers tell "no tip seen" from a real reading, so UNKNOWN never goes on the topic.
		orchestrator.getOrCreateTopic(DIRECTION_TOPIC, TipDirection.class);
	}

	/**
	 * Runs on every vision poll. Publishes only once the same-side cluster has stayed visible for the whole
	 * confirmation window; any event without a qualifying sighting (dead zone, off-side only, nothing usable,
	 * no pose) resets the window and publishes nothing, leaving the last direction latched.
	 */
	@SubscribedTo(topic = TARGETS_TOPIC)
	public void onTargets(List<ClusterTarget> targets) {
		if (targets == null) {
			clearCandidate();
			return;
		}
		Pose pose = follower == null ? null : follower.pose();
		if (pose == null) {
			clearCandidate();
			return;
		}
		this.poseY = pose.y();

		TipDirection side = sideAt(pose.y());
		if (side == TipDirection.UNKNOWN) {
			// Between the anchors: ignore every tag and keep the last side and direction.
			clearCandidate();
			return;
		}
		this.robotSide = side;

		ClusterTarget match = firstUsableOnSide(targets, side);
		if (match == null) {
			// Nothing usable of ours on this side (off-side clusters don't count): keep the latched direction.
			clearCandidate();
			return;
		}

		long now = System.nanoTime();
		if (candidate != side) {
			candidate = side;
			candidateSinceNanos = now;
		}
		this.visibleCluster = match.name;

		double confirmMs = Math.max(0.0, TipDetectionConfig.confirmMs);
		if ((now - candidateSinceNanos) / 1_000_000.0 >= confirmMs) {
			this.direction = side;
			orchestrator.publish(DIRECTION_TOPIC, side);
		}
	}

	// Half of the field for a pose Y, from the anchor Ys instead of the 70.5 midline. Audience is below the
	// audience anchor; scoring is above that anchor mirrored across the midline (the scoring anchor's Y, the
	// same for both alliances). Between the anchors is the dead zone, reported as UNKNOWN.
	private static TipDirection sideAt(double y) {
		double audienceAnchorY = FieldMap.RED_AUDIENCE_Y;
		double scoringAnchorY = FieldMap.mirror(audienceAnchorY);
		if (y < audienceAnchorY) {
			return TipDirection.AUDIENCE;
		}
		if (y > scoringAnchorY) {
			return TipDirection.SCORING;
		}
		return TipDirection.UNKNOWN;
	}

	// First usable target on the given half, or null. usable() already restricts to our alliance and fresh
	// frames, so this only has to match the half.
	private static ClusterTarget firstUsableOnSide(List<ClusterTarget> targets, TipDirection side) {
		for (ClusterTarget target : targets) {
			if (target != null && target.usable() && halfOf(target.name) == side) {
				return target;
			}
		}
		return null;
	}

	// The half a cluster name is on, from its "RED SCORING" style suffix. Names without an AUDIENCE/SCORING
	// suffix (single-tag detections) carry no half and are ignored rather than guessed at.
	private static TipDirection halfOf(String name) {
		if (name == null) {
			return TipDirection.UNKNOWN;
		}
		if (name.endsWith("SCORING")) {
			return TipDirection.SCORING;
		}
		if (name.endsWith("AUDIENCE")) {
			return TipDirection.AUDIENCE;
		}
		return TipDirection.UNKNOWN;
	}

	private void clearCandidate() {
		candidate = TipDirection.UNKNOWN;
		candidateSinceNanos = 0L;
	}

	/** Last confirmed tip direction, or UNKNOWN if none has been confirmed yet. */
	public TipDirection getDirection() {
		return direction;
	}

	/** Last half the robot was classified on outside the anchor dead zone, or UNKNOWN if not yet. */
	public TipDirection getRobotSide() {
		return robotSide;
	}

	/** True once a tip has been confirmed and published. */
	public boolean isTipped() {
		return direction != TipDirection.UNKNOWN;
	}

	/** Primary driver-station line. */
	public void publishTelemetry(Telemetry telemetry) {
		String pending = "";
		if (candidate != TipDirection.UNKNOWN) {
			long elapsedMs = (System.nanoTime() - candidateSinceNanos) / 1_000_000L;
			pending = String.format(
					Locale.US,
					"  confirming %s %d/%.0fms",
					candidate,
					elapsedMs,
					Math.max(0.0, TipDetectionConfig.confirmMs));
		}
		telemetry.addData(
				"Hive tip",
				"%s  side %s  seen %s  y %s%s",
				direction,
				robotSide,
				visibleCluster,
				Double.isNaN(poseY)
						? "--"
						: String.format(Locale.US, "%.1f", poseY),
				pending);
	}
}
