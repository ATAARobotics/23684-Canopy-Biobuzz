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
		audienceFlowerIntake1 = pose(8.2, 42.5, 180);
		audienceFlowerIntake2 = pose(13.2, 42.5, 180);
		audienceFlowerLeave = pose(29.5, 42.5, 180);
		toGarden = pose(8.16, 18.71, 270);
		pickupGarden = pose(8.16, 10.75, 270);
		thenShootScoring = pose(30, 30, 41.9168);
		audiencePark = pose(14, 97.34, 0);
		audienceParkControl = pose(3, 38.9097, 0);
		audienceshoot = pose(33.74, 11.15, 180);

		audiencePushPark1 = pose(8.54, 71.45, 270);

		startScoring = pose(61.69, 134.65, 270);
		startScoringIntakeBack = pose(61.69, 141 - 8.45, 90);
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

		parkingZoneStart = pose(7.8945, 59.4873, 90);
		parkingZoneAlliancePush = pose(7.8945, 82.0361, 270);
		toFlowerScoringControl1 = pose(16.8906, 81.2109, 0);

		startSolo = pose(61.69, 6.45, 270);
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
