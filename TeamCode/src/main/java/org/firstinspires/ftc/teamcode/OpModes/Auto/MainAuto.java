package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.autonomy.ftc.StateMachineOpMode;
import com.aaravlabs.engram.recorder.EngramSession;
import com.aaravlabs.safepedropathing.api.Paths;
import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.AlliancePushPark;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.AutoContext;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.BlindCrossSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.BlindWallSweepSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.FeedCoordinator;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.FlowerAudienceSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.FlowerScoringSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.FollowPathState;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.FollowPathState.EndStrategy;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.GardenSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.GoShootAudienceSideSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.GoToShootChannelSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.GoToShootOnScoring;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.ShootingSub;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.WaitForTipState;
import org.firstinspires.ftc.teamcode.Subsystems.BulkCache;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.MatchGate;
import org.firstinspires.ftc.teamcode.Subsystems.RGBIndicatior;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;
import org.firstinspires.ftc.teamcode.Subsystems.TipDetection;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.PointOfInterest;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.VisionCameraPose;
import org.firstinspires.ftc.teamcode.Utils.EngramSupport;
import org.firstinspires.ftc.teamcode.Utils.Team;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Base OpMode for the autonomous routines: builds the subsystems the states drive and turns a
 * {@link AutoStates} step into the state that runs it. The states themselves live in
 * {@link org.firstinspires.ftc.teamcode.OpModes.Auto.States}; subclasses supply the starting pose,
 * alliance, and ordered route via {@link #setRoute()}.
 */
public abstract class MainAuto extends StateMachineOpMode {

	// Where the Hood is parked once the match gate releases hardware writes, matching
	// MainTeleOp's HOOD_RELEASE_POSITION.
	private static final double HOOD_RELEASE_POSITION = 0.20;

	public enum AutoStates {
		waitForTip,
		shootPreload,
		leaveScoring,
		leaveAudience,
		leavePushAlliance,
		goToGarden,
		goToGardenShooting,
		pickFromFlowerAudience,
		pickFromFlowerAudienceDirect,
		pickFromFlowerScoring,
		parkScoringPreLoadOnly,
		parkScoring,
		parkAudience,
		parkAudienceDirect,
		parkAudienceWhilePushing,
		shoot,
		goToShootScoring,
		goToShootAudience,
		goToShootChannel1,
		goToShootChannel2,
		goToShootChannel3,
		blindCrossChannel2,
		blindCrossChannel3,
		blindCrossChannel2Audience,
		blindWallSweep,
		goToAudienceFlowerLeave,
		goToAudienceFlowerLeaveKeepHeading,
		transitRedScoring;
	}

	List<State> autoStates;
	Follower follower;

	Poses poses;

	/** Everything the states share: follower, poses, orchestrator, telemetry and the pose cursor. */
	private AutoContext ctx;

	private BulkCache bulkCache;
	private Shooter shooter;
	private ShooterKicker shooterKicker;
	private RGBIndicatior rgbIndicatior;
	private Hood hood;
	private AprilTagVision vision;
	private TipDetection tipDetection;
	private Turret turret;

	private FlowerChopper flowerChopper;

	// Records every publish made through the orchestrator to a .engram file on the robot;
	// null when recording could not start.
	private EngramSession engram;

	Elevator elevator;

	private Gate gate;
	private Intake intakeNode;

	public void setRoute() {}

	public void addStep(AutoStates state) {
		autoStates.add(getState(state));
	}

	/** A named wait, so the Driver Station never shows a bare "Wait". */
	public void addStep(String name, int wait) {
		autoStates.add(new WaitState(name, wait));
	}

	protected abstract Pose getStartingPose();

	/** Which alliance this auto drives for; picks the side of the field the poses are laid out on. */
	protected abstract Team getTeam();

	private State getState(AutoStates state) {
		switch (state) {
			case waitForTip:
				return new WaitForTipState(ctx);
			case shootPreload:
				return shootingSub();
			case leaveScoring:
				return idleLeg(new FollowPathState(
						ctx,
						"LeaveScoringState",
						EndStrategy.AT_PARAMETRIC_END,
						start -> Paths.line(start, ctx.poses().scoringFlowerLeave).constant(start)));
			case leaveAudience:
				return idleLeg(new FollowPathState(
						ctx,
						"LeaveAudienceState",
						EndStrategy.AT_PARAMETRIC_END,
						start -> Paths.line(start, ctx.poses().audienceLeave).constant(start)));
			case leavePushAlliance:
				return idleLeg(new FollowPathState(
						ctx,
						"LeavePushAlliance",
						EndStrategy.SETTLED,
						start -> Paths.line(start, ctx.poses().parkingZoneAlliancePush).constant(start)));
			case goToGarden:
				return gardenSub(false);
			case goToGardenShooting:
				return gardenSub(true);
			case pickFromFlowerScoring:
				return flowerScoringSub();
			case pickFromFlowerAudience:
				return flowerAudienceSub(false);
			case pickFromFlowerAudienceDirect:
				return flowerAudienceSub(true);
			case parkScoringPreLoadOnly:
				return idleLeg(new FollowPathState(
						ctx,
						"PreloadParkScoringState",
						EndStrategy.SETTLED,
						start -> Paths.curve(
								start,
								ctx.poses().scoringParkControl1,
								ctx.poses().scoringParkControl2,
								ctx.poses().scoringPark)
								.constant(start)));
			case parkScoring:
				return idleLeg(new FollowPathState(
						ctx,
						"ParkScoringState",
						EndStrategy.SETTLED,
						start -> Paths.line(start, ctx.poses().scoringPark).constant(start)));
			case parkAudience:
				return idleLeg(new FollowPathState(
						ctx,
						"ParkAudienceState",
						EndStrategy.SETTLED,
						start -> Paths.curve(start, ctx.poses().audienceParkControl, ctx.poses().audiencePark)
								.linear(start, ctx.poses().audiencePark)));
			case parkAudienceDirect:
				return idleLeg(new FollowPathState(
						ctx,
						"ParkAudienceDirectState",
						EndStrategy.SETTLED,
						start -> Paths.line(start, ctx.poses().audiencePark).linear(start, ctx.poses().audiencePark)));
			case shoot:
				return shootingSub();
			case goToShootScoring:
				return GoShootOnScoringSide();
			case goToShootAudience:
				return GoShootOnAudienceSide();
			case parkAudienceWhilePushing:
				return PushAlliencePark();
			case goToShootChannel1:
				return goToShootChannelSub(ctx.poses().channel1Shoot, null);
			case goToShootChannel2:
				return goToShootChannelSub(ctx.poses().channel2Shoot, null);
			case goToShootChannel3:
				// Curve through the red lane's scoring control and turn toward blue on the scoring side of the frame,


				// so the approach never crosses the HIVE frame the way a straight line would.


				return goToShootChannelSub(ctx.poses().channel3Shoot, ctx.poses().firstFlowerControl1);
			case blindCrossChannel2:
				// Bowed toward the red side through the control pose so the body clears the frame's red face


				// while crossing its latitude (the straight start->shoot line grazes it).


				return new BlindCrossSub(ctx, ctx.poses().channel2Shoot, ctx.poses().channel2BlindControl);
			case blindCrossChannel3:
				return new BlindCrossSub(ctx, ctx.poses().channel3Shoot);
			case blindCrossChannel2Audience:
				return new BlindCrossSub(ctx, ctx.poses().channel2ShootAudience);
			case blindWallSweep:
				return new BlindWallSweepSub(ctx);
			case transitRedScoring:
				// Transit only (feed idle) to the red-scoring transit point, so the


				// next leg (garden, a flower approach) starts red/scoring of the frame instead


				// of cutting its red-scoring corner on a straight diagonal.


				return idleLeg(new FollowPathState(
						ctx,
						"TransitRedScoringState",
						EndStrategy.NOT_FOLLOWING,
						start -> Paths.line(start, ctx.poses().redScoringTransit).linear(start, ctx.poses().redScoringTransit)));
			case goToAudienceFlowerLeaveKeepHeading:
				// Same transit, but keep the heading the robot arrives with instead of turning


				// to the leave pose's heading: coming out of the garden corner, a linear


				// heading change sweeps the body's diagonal through the walls while the centre


				// is still in the corner. Keeping the garden heading (audience-ward) until the flower


				// leave pose, far from any wall, avoids the sweep.


				return idleLeg(new FollowPathState(
						ctx,
						"ToAudienceFlowerLeaveKeepHeadingState",
						EndStrategy.NOT_FOLLOWING,
						start -> Paths.line(start, ctx.poses().audienceFlowerLeave).constant(start)));
			case goToAudienceFlowerLeave:
				// Transit only (feed idle): puts the robot at the audience flower's leave pose,


				// the proven entry point for the scoring-flower approach, without collecting.


				return idleLeg(new FollowPathState(
						ctx,
						"ToAudienceFlowerLeaveState",
						EndStrategy.NOT_FOLLOWING,
						start -> Paths.line(start, ctx.poses().audienceFlowerLeave).linear(start, ctx.poses().audienceFlowerLeave)));
		}
		return null;
	}

	private Submachine shootingSub() {
		return new ShootingSub(ctx, gate, shooterKicker, flowerChopper);
	}

	private Submachine gardenSub(boolean shooting) {
		return new GardenSub(ctx, gate, shooterKicker, flowerChopper, shooting);
	}

	private Submachine flowerScoringSub() {
		return new FlowerScoringSub(ctx, flowerChopper, gate, shooterKicker);
	}

	private Submachine flowerAudienceSub(boolean directApproach) {
		return new FlowerAudienceSub(ctx, flowerChopper, directApproach);
	}

	private Submachine goToShootChannelSub(Pose shootPose, Pose control) {
		return new GoToShootChannelSub(ctx, flowerChopper, gate, shooterKicker, shootPose, control);
	}

	private Submachine GoShootOnScoringSide() {
		return new GoToShootOnScoring(ctx, flowerChopper, gate, shooterKicker);
	}

	/**
	 * A plain transit/parking leg with the feed idle for its duration, so a phase's powers
	 * (or a remembered depart floor) never leak into a leg that asked for neither.
	 */
	private State idleLeg(FollowPathState leg) {
		return ctx.feed().hold(FeedCoordinator.Phase.IDLE, leg);
	}

	private Submachine GoShootOnAudienceSide() {
		return new GoShootAudienceSideSub(ctx, flowerChopper, gate, shooterKicker);
	}

	private Submachine PushAlliencePark() {
		return new AlliancePushPark(ctx);
	}

	/**
	 * Auto has no gamepad to press the gate's release button, so release the writes as
	 * the route starts. Publishing the override's {@code false} value tells the
	 * {@link MatchGate} to let hardware writes flow for the rest of the routine.
	 */
	@Override
	protected void onRouteStarted() {
		if (engram != null) {
			engram.markStart();
		}
		orchestrator.publish(MatchGate.OVERRIDE_TOPIC, false);
	}

	/**
	 * Prints the route tree to the log once, at INIT, so what is about to run can be checked
	 * against what was meant to run while there is still time to fix it.
	 */
	@Override
	protected void onRouteInited() {
		if (machine() != null) {
			orchestrator.log("route:\n" + machine().describeRoute());
		}
	}

	protected List<State> buildStates() {

		// Start recording before anything registers, so every publish in the route is
		// captured. A storage failure must never keep the OpMode from initializing, so
		// recording degrades to off instead of throwing. StateMachineOpMode's lifecycle
		// hooks are final, so there is no onSafeStop to close from here; instead a tiny
		// node closes the session when SafeOpMode.stop() closes the orchestrator, which
		// closes every registered node on the way out.
		try {
			engram = EngramSupport.start(this, orchestrator);
			orchestrator = engram.orchestrator();
			EngramSession recording = engram;
			orchestrator.registerNode(
					"engram", new Node(orchestrator) {
						@Override
						public void close() {
							recording.close();
						}
					});
		} catch (IOException e) {
			orchestrator.warn("engram: could not start recording: " + e.getMessage());
		}

		// A previous match's final pose must not leak into this run; it is re-recorded as the
		// route drives and read by the TeleOp that follows.
		Poses.clearFinalPose();

		follower = Constants.create(safeMap);
		poses = Poses.onSide(follower, getTeam());
		Pose lastPath = getStartingPose();
		follower.setPose(lastPath);
		autoStates = new ArrayList<>();
		autoStates.add(new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION)));
		ctx = new AutoContext(follower, poses, orchestrator, telemetry, lastPath);

		// The gate holds hardware writes before any other subsystem attempts to run.
		orchestrator.registerNode("matchGate", new MatchGate(orchestrator));

		// Same subsystems TeleOp uses, registered before any state runs.
		bulkCache = new BulkCache(orchestrator, safeMap, BulkCache.Mode.AUTO);
		orchestrator.registerNode("bulkCache", bulkCache);

		SafeDevice<DcMotorEx> intake = safeMap.device(DcMotorEx.class, "intake");
		intakeNode = new Intake(orchestrator, intake);
		orchestrator.registerNode("intake", intakeNode);

		shooter = new Shooter(orchestrator, safeMap.device(DcMotorEx.class, "pollenShooter"), "g2");
		orchestrator.registerNode("shooter", shooter);

		shooterKicker = new ShooterKicker(orchestrator, safeMap.device(DcMotorEx.class, "shooterKicker"));
		orchestrator.registerNode("shooterKicker", shooterKicker);

		hood = new Hood(orchestrator, safeMap.device(Servo.class, "hoodServo"));
		orchestrator.registerNode("hood", hood);

		// Park the Hood at the same position TeleOp uses once the match gate releases
		// hardware writes, so auto starts from the same hood position.
		orchestrator.subscribe(MatchGate.HELD_TOPIC, Boolean.class, held -> {
			if (Boolean.FALSE.equals(held)) {
				hood.moveTo(HOOD_RELEASE_POSITION);
			}
		});

		gate = new Gate(orchestrator, safeMap.device(Servo.class, "gate"));
		orchestrator.registerNode("gate", gate);

		// Auto drives the elevator through its override, like the Hood.
		elevator = new Elevator(orchestrator, safeMap.device(DcMotorEx.class, "elevator"));
		orchestrator.registerNode("elevator", elevator);

		// The states tag their legs with feed phases through this; it owns every intake and
		// elevator override auto sets from here on.
		ctx.setFeed(new FeedCoordinator(intakeNode, elevator));

		// The OpMode's alliance decides which HIVE cell the turret aims at, so the auto is right
		// without any Panels alliance switch being set to match.
		char allianceLetter = getTeam().allianceLetter();

		// Turret shares the intake motor as its encoder, as in MainTeleOp, and aims from the follower.
		turret = new Turret(
				orchestrator,
				safeMap,
				safeMap.device(CRServo.class, "turretServo1"),
				safeMap.device(CRServo.class, "turretServo2"),
				intake,
				follower,
				"g2",
				allianceLetter);
		orchestrator.registerNode("turret", turret);

		// Same vision stack TeleOp runs. TipDetection subscribes to vision/targets, so the camera has to
		// exist here too; it only reads cluster names/flags plus the follower pose, so the assumed-zero
		// robot heading (no Pedro node publishes it in auto) does not affect it.
		vision = new AprilTagVision(
				orchestrator, safeMap.raw(), new VisionCameraPose(), new PointOfInterest("AIM"), allianceLetter);
		orchestrator.registerNode("vision", vision);

		tipDetection = new TipDetection(orchestrator, follower);
		orchestrator.registerNode("tipDetection", tipDetection);

		flowerChopper = new FlowerChopper(orchestrator, safeMap.device(Servo.class, "flowerChopper"));
		orchestrator.registerNode("flowerChopper", flowerChopper);

		rgbIndicatior = new RGBIndicatior(
				orchestrator, safeMap.device(Servo.class, "rgbLeft"), safeMap.device(Servo.class, "rgbRight"));
		orchestrator.registerNode("RGBIndicator", rgbIndicatior);
		rgbIndicatior.autoMode = true;

		setRoute();

		follower.holdEnd.set(true);

		return autoStates;
	}
}
