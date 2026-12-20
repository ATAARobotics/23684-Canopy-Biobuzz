package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.Orchestrator;
import java.util.Objects;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.OpModes.Auto.Poses;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/** Shared auto state: follower, poses, orchestrator, telemetry, and the pose cursor the next path starts from. */
public final class AutoContext {

	private final Follower follower;
	private final Poses poses;
	private final Orchestrator orchestrator;
	private final Telemetry telemetry;

	// Where the next path starts. Only advanceTo() moves it.
	private Pose lastPose;

	// The feed-train phase owner. Set by MainAuto once the intake and elevator nodes exist,
	// which is after this context is built; every state that tags a leg with a phase needs it.
	private FeedCoordinator feed;

	public AutoContext(Follower follower, Poses poses, Orchestrator orchestrator, Telemetry telemetry, Pose lastPose) {
		this.follower = follower;
		this.poses = poses;
		this.orchestrator = orchestrator;
		this.telemetry = telemetry;
		this.lastPose = lastPose;
	}

	public Follower follower() {
		return follower;
	}

	public Poses poses() {
		return poses;
	}

	public Orchestrator orchestrator() {
		return orchestrator;
	}

	public Telemetry telemetry() {
		return telemetry;
	}

	public Pose lastPose() {
		return lastPose;
	}

	public void advanceTo(Pose pose) {
		lastPose = pose;
	}

	/** Hands this context the feed coordinator the states tag their legs with. */
	public void setFeed(FeedCoordinator feed) {
		this.feed = feed;
	}

	/** The feed coordinator owning intake/elevator phase powers for this route. */
	public FeedCoordinator feed() {
		return Objects.requireNonNull(feed, "no feed coordinator set on this context");
	}

	/** Whether the follower is slow enough and close enough to its endpoint to call the move done. */
	public boolean settledAtEnd() {
		return Math.abs(follower.tangentialVelocity()) < Constants.foresightConfig.velocityConstraint.get()
				&& follower.distanceToEndpoint() < 4;
	}

	public void logDriveTelemetry() {
		double x = follower.pose().x();
		telemetry.addData("Channel", FieldMap.channel(poses.isMirrored() ? FieldMap.mirror(x) : x));
		telemetry.addData("Settled?", settledAtEnd());
		telemetry.addData("Velocity", follower.tangentialVelocity());
		telemetry.addData("Predicted Velocity", Constants.foresightConfig.velocityConstraint.get());
		telemetry.addData("Distance to end", follower.distanceToEndpoint());
		Poses.setFinalPose(follower.pose());
	}
}
