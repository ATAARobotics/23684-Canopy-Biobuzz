package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.api.PoseFactory;
import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Utils.Team;

/**
 * Field poses for the autonomous routes, in Pedro inches and degrees.
 *
 * <p>Coordinates are authored once for the red half of the field. {@link #onSide} hands back the same poses
 * rotated 180° about the field's center for the blue half, so a blue auto is the red auto flipped rather
 * than a second set of hand-tuned numbers.
 */
public class Poses {

	public static Pose finalPose = new Pose(0, 0, 0);

	// True once an auto routine has recorded a final pose. An explicit flag rather than a
	// (0, 0, 0) sentinel, so a genuine origin pose is still recognised as "set".
	private static boolean finalPoseSet = false;

	public static boolean hasFinalPose() {
		return finalPoseSet;
	}

	/** Records the robot's final auto pose so the following TeleOp can start from it. */
	public static void setFinalPose(Pose pose) {
		finalPose = pose;
		finalPoseSet = true;
	}

	/**
	 * Clears the recorded final pose. Call at the start of an auto routine so a stale pose from a
	 * previous match (these statics outlive a single OpMode) is not reused by the following TeleOp.
	 */
	public static void clearFinalPose() {
		finalPose = new Pose(0, 0, 0);
		finalPoseSet = false;
	}

	private static final PoseFactory DEGREES = PoseFactory.degrees();

	// Audience half.
	public final Pose startAudience;
	public final Pose audienceLeave;
	public final Pose audienceFlowerIntake1;
	public final Pose audienceFlowerIntake2;
	public final Pose audienceFlowerLeave;
	public final Pose toGarden;
	public final Pose pickupGarden;
	public final Pose thenShootScoring;
	public final Pose audiencePark;
	public final Pose audienceParkControl;
	public final Pose audienceshoot;

	public final Pose audiencePushPark1;

	// Scoring half.
	public final Pose startScoring;
	public final Pose startScoringIntakeBack;
	public final Pose scoringLeave;
	public final Pose scoringFlowerIntake1;

	public final Pose scoringFlowerIntake2;
	public final Pose scoringFlowerLeave;
	public final Pose scoringPark;
	public final Pose scoringParkControl1;
	public final Pose scoringParkControl2;

	// depart -> shoot -> garden -> shoot -> flower -> shoot -> flower -> shoot -> park
	public final Pose firstShoot;
	public final Pose secondShootStart;
	public final Pose secondShoot;
	public final Pose thirdShoot;
	public final Pose fourthShootStart;
	public final Pose fourthShoot;

	public final Pose secondShootControl1;
	public final Pose secondShootControl2;
	public final Pose firstFlowerControl1;
	public final Pose thirdShootControl1;
	public final Pose secondFlowerControl1;
	public final Pose secondFlowerControl2;
	public final Pose fourthShootControl1;
	public final Pose parkControl1;

	public final Pose scoringToGardenThrough1;
	public final Pose scoringToGardenThrough2;
	public final Pose ScoringToGardenThrough3;
	public final Pose ScoringToGardenThrough4;
	public final Pose scoringToGardenSegment1Heading;
	public final Pose scoringToGardenSegment2Start;
	public final Pose scoringToGardenSegment2End;

	public final Pose parkingZoneStart;
	public final Pose parkingZoneAlliancePush;
	public final Pose toFlowerScoringControl1;

	// Solo route starts on the audience side, near the audience flower.
	public final Pose startSolo;

	// Channel routes: start on the audience end of a channel lane, shoot from the scoring end
	// of the same lane. Lanes are 23.5 in wide along X (see FieldMap.channel), so channel 1/2/3
	// are centred near X=11.75/35.25/58.75; channel2Shoot keeps the channel-2 branch's measured
	// pose. The audience-end shoot poses are the scoring-end ones mirrored across the centre
	// line, for routes that cross back and shoot what they scooped up on the way.
	public final Pose startChannel1;
	public final Pose startChannel2;
	public final Pose startChannel3;
	public final Pose channel1Shoot;
	public final Pose channel2Shoot;
	public final Pose channel3Shoot;
	public final Pose channel2ShootAudience;
	public final Pose channel3ShootAudience;

	// Red-scoring transit point (X<70.5 is red, Y>70.5 is scoring; near firstFlowerControl1,
	// far enough toward larger X that the garden leg out of it clears the audience flower):
	// routes that need to get from the scoring flower / channel 3 shoot poses to the garden or
	// audience flower come through here instead of cutting the frame's red-scoring corner on a
	// straight diagonal, and facing audience-ward means the garden leg out of here needs no
	// spin (the turret aims at any shot taken nearby).
	public final Pose redScoringTransit;

	// Control point bowing the channel 2 blind crossing toward the red side, so the body
	// clears the HIVE frame's red face while crossing its Y range (straight lane grazes it).
	public final Pose channel2BlindControl;

	// Solo three-tip blind sweep at the centre line (Y=70.5): face the red wall (180°) at
	// X=24.5, then intake blindly toward it into the wall at X=6.5, for pollen that fell there.
	public final Pose sweepStart;
	public final Pose sweepEnd;

	// True once the poses are mirrored, so the same field coordinates serve both alliances.
	private final boolean mirrored;

	/** Poses for one alliance's half of the field. Blue is the red half rotated 180° about the field center. */
	public static Poses onSide(Follower follower, Team team) {
		return new Poses(follower, team == Team.BLUE);
	}

	private Poses(Follower follower, boolean mirrored) {
		this.mirrored = mirrored;

		startAudience = pose(61.69, 6.45, 90);
		audienceLeave = pose(61.69, 18, 90);
		// Deepest wiggle pose keeps the chopper-down front (36.8 cm inside the flower, see
		// doc/robot-dimensions.md) 1 in clear of the wall; the old 13.2 target put that front
		// 1.29 in past the wall, so the robot rammed and clipped it instead of reaching it.
		audienceFlowerIntake1 = pose(36.8 / 2.54 + 1, 42.5, 180);
		audienceFlowerIntake2 = pose(36.8 / 2.54 + 3, 42.5, 180);
		audienceFlowerLeave = pose(29.5, 42.5, 180);
		toGarden = pose(8.16, 18.71, 270);
		pickupGarden = pose(8.16, 10.75, 270);
		thenShootScoring = pose(30, 30, 41.9168);
		audiencePark = pose(14, 97.34, 0);
		audienceParkControl = pose(3, 38.9097, 0);
		audienceshoot = pose(33.74, 11.15, 180);

		audiencePushPark1 = pose(8.54, 71.45, 270);

		startScoring = pose(61.69, 141 - 16.4 / 2.54, 270);
		startScoringIntakeBack = pose(61.69, 141 - 22.55 / 2.54, 90);
		scoringLeave = pose(60.3538, 116.909, 90);
		scoringFlowerIntake1 = pose(50.2697, 127.30, 90);
		scoringFlowerIntake2 = pose(43.2697, 127.30, 90);
		scoringFlowerLeave = pose(51.357346875, 113.5348046875, 90);
		scoringPark = pose(14, 115.79, 90);
		scoringParkControl1 = pose(52.0623, 99.3749, 0);
		scoringParkControl2 = pose(32.0284, 126.9064, 0);

		scoringToGardenThrough1 = pose(60.7618, 91.4451, 0);
		scoringToGardenThrough2 = pose(60.7618, 59.52, 0);
		ScoringToGardenThrough3 = pose(58.3628, 25.0021, 0);
		ScoringToGardenThrough4 = pose(38.1448, 13.005, 0);
		scoringToGardenSegment1Heading = pose(10.9958, 19.0565, 90);
		scoringToGardenSegment2Start = pose(10.9958, 19.0565, 90);
		scoringToGardenSegment2End = pose(10.9958, 19.0565, 270);

		firstShoot = pose(56, 10, 180);
		secondShootStart = pose(10, 10, 180);
		secondShoot = pose(53, 124, 90);
		thirdShoot = pose(53, 124, 90);
		fourthShootStart = pose(12, 47, 180);
		fourthShoot = pose(56, 10, 90);

		secondShootControl1 = pose(24, 54, 0);
		secondShootControl2 = pose(20, 122, 0);
		firstFlowerControl1 = pose(20, 119, 0);
		thirdShootControl1 = pose(46, 119, 0);
		secondFlowerControl1 = pose(16, 97, 0);
		secondFlowerControl2 = pose(40, 47, 0);
		fourthShootControl1 = pose(58, 36, 0);
		parkControl1 = pose(32, 40, 0);

		parkingZoneStart = pose(22.1 / 2.54, 59.4873, 90);
		parkingZoneAlliancePush = pose(22.1 / 2.54, 82.0361, 270);
		toFlowerScoringControl1 = pose(16.8906, 81.2109, 0);

		startSolo = pose(61.69, 22.55 / 2.54, 270);

		// Channel 1's start: channel 2's start Y and heading, X = 47 - 40.2755906 + 23.5
		// = 30.2244094. Its shoot pose faces audience-ward (270°), back down the lane: the
		// turret aims regardless, and arriving audience-facing means the garden leg that
		// follows needs no 180° spin hugging the red wall.
		startChannel1 = pose(30.2244094, 8.7007874, 180);
		startChannel2 = pose(40.2755906, 8.7007874, 180);
		startChannel3 = pose(58.75, 8.7007874, 180);
		channel1Shoot = pose(12, 122, 270);
		// Branch pose position, but facing audience-ward like channel1Shoot: arriving
		// audience-facing makes the garden leg spin-free and widens its pass by the audience flower.
		channel2Shoot = pose(34, 122, 270);
		channel3Shoot = pose(58.75, 122, 90);
		channel2ShootAudience = pose(34, 19, 270);
		channel3ShootAudience = pose(58.75, 19, 270);

		redScoringTransit = pose(32, 119, 270);
		channel2BlindControl = pose(30, 65, 90);

		sweepStart = pose(24.5, 70.5, 180);
		sweepEnd = pose(6.5, 70.5, 180);
	}

	public boolean isMirrored() {
		return mirrored;
	}

	private Pose pose(double x, double y, double headingDegrees) {
		Pose pose = DEGREES.of(x, y, headingDegrees);
		return mirrored ? mirror(pose) : pose;
	}

	/** Mirrors a pose through the field's center: X, Y, and heading all flip. */
	public static Pose mirror(Pose pose) {
		return pose.withX(FieldMap.mirror(pose.x()))
				.withY(FieldMap.mirror(pose.y()))
				.withHeading(pose.heading() + Math.PI);
	}
}
