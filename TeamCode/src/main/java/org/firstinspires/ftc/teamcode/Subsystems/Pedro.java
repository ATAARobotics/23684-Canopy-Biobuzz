package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import com.aaravlabs.synapse.ftc.SafeHardwareMap;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/** Owns the whole Pedro follower (localizer, drivetrain, Foresight) and publishes the field pose. */
public class Pedro extends Node {

	// The constructor sets motor directions and zero-power behavior on all four motors, so its
	// config must agree with the Drive node.
	private final Follower follower;
	// Pose the g2 A button restores, or null when this node was built without one.
	private final Pose resetPose;
	// Field poses the g1 reset restores, already mirrored for blue, one per face button:
	// audience (B), scoring (X), flower (A), parking (Y). Any may be null to unbind it.
	private final Pose audienceResetPose;
	private final Pose scoringResetPose;
	private final Pose flowerResetPose;
	private final Pose parkingResetPose;
	private volatile Pose pose;

	public Pedro(Orchestrator orchestrator, SafeHardwareMap safeMap) {
		this(orchestrator, safeMap, null);
	}

	/**
	 * @param resetPose pose that g2 A restores, or null to leave the button unbound
	 */
	public Pedro(Orchestrator orchestrator, SafeHardwareMap safeMap, Pose resetPose) {
		this(orchestrator, safeMap, resetPose, null, null, null, null);
	}

	/**
	 * @param resetPose         pose that g2 A restores, or null to leave the button unbound
	 * @param audienceResetPose g1 B pose, or null to unbind it
	 * @param scoringResetPose  g1 X pose, or null to unbind it
	 * @param flowerResetPose   g1 A pose, or null to unbind it
	 * @param parkingResetPose  g1 Y pose, or null to unbind it
	 */
	public Pedro(
			Orchestrator orchestrator,
			SafeHardwareMap safeMap,
			Pose resetPose,
			Pose audienceResetPose,
			Pose scoringResetPose,
			Pose flowerResetPose,
			Pose parkingResetPose) {
		super(orchestrator);
		this.follower = Constants.create(safeMap);
		this.resetPose = resetPose;
		this.audienceResetPose = audienceResetPose;
		this.scoringResetPose = scoringResetPose;
		this.flowerResetPose = flowerResetPose;
		this.parkingResetPose = parkingResetPose;
		this.pose = follower.pose();
	}

	/** g2 A: put the robot back at the reset pose and clear the turret's corrections, like the g1 resets. */
	@SubscribedTo(topic = "g2/a/rising")
	public void g2ResetPose() {
		if (resetPose != null) {
			setStartPose(resetPose);
			orchestrator.publish(Turret.RESET_OFFSETS_TOPIC, true);
		}
	}

	/** g1 B: put the robot back at the audience pose. */
	@SubscribedTo(topic = "g1/b/rising")
	public void g1ResetAudience() {
		resetTo(audienceResetPose);
	}

	/** g1 X: put the robot back at the scoring pose. */
	@SubscribedTo(topic = "g1/x/rising")
	public void g1ResetScoring() {
		resetTo(scoringResetPose);
	}

	/** g1 A: put the robot back at the flower pose. */
	@SubscribedTo(topic = "g1/a/rising")
	public void g1ResetFlower() {
		resetTo(flowerResetPose);
	}

	/** g1 Y: put the robot back at the parking pose. */
	@SubscribedTo(topic = "g1/y/rising")
	public void g1ResetParking() {
		resetTo(parkingResetPose);
	}

	/**
	 * Put the robot back at a field pose and clear the turret's manual aim/lateral corrections. The
	 * caller supplies the pose already mirrored for the blue alliance.
	 *
	 * <p>The Pinpoint's internal IMU calibrates its "zero offset" so it can accurately track the robot
	 * heading. It is critical that the robot be stationary when this zero offset measurement is taken; a
	 * "bad" zero offset makes the estimated heading drift while the robot is stationary. The calibration
	 * takes approximately 0.25 seconds. The Pinpoint captures a zero offset when it first receives power,
	 * but it can also be manually triggered through the I²C interface.
	 *
	 * <p>Source: GoBILDA Pinpoint user guide,
	 * <a href="https://www.gobilda.com/content/user_manuals/3110-0002-0001%20User%20Guide.pdf">3110-0002-0001 User Guide</a>.
	 */
	private void resetTo(Pose fieldPose) {
		if (fieldPose != null) {
			setStartPose(fieldPose);
			orchestrator.publish(Turret.RESET_OFFSETS_TOPIC, true);
		}
	}

	/** The follower that build paths or read raw odometry. */
	public Follower follower() {
		return follower;
	}

	/** Sets the field pose. Call from OpMode init only, never from a periodic loop.
	 * @param startPose x, y in inches, heading in CCW-positive radians */
	public void setStartPose(Pose startPose) {
		follower.setPose(startPose);
		pose = startPose;
	}

	@RunPeriodically(hz = 50)
	public void update() {
		follower.update();
		Pose p = follower.pose();
		pose = p;

		orchestrator.publish("robot/pose/x", p.x());
		orchestrator.publish("robot/pose/y", p.y());
		// Heading is CCW-positive radians (Pedro convention). Converted to degrees only at publish.
		orchestrator.publish("robot/pose/headingRad", follower.pose().heading());
		orchestrator.publish("vision/robotHeading", Math.toDegrees(p.heading()));
	}

	/** Cached pose. Safe to read from any thread. */
	public Pose getPose() {
		return pose;
	}
}
