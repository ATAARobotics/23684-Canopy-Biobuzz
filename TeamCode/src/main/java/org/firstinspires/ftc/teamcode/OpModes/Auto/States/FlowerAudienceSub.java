package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.safepedropathing.api.Paths;
import com.aaravlabs.safepedropathing.math.Pose;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.FollowPathState.EndStrategy;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Drive to the audience-half flower, pause to let the intake grab it, then leave. Feed powers
 * are the standardized phases (see {@link FeedCoordinator}): pre-run on the way in, full power
 * while wiggling, and a gentle clear only on the drive away.
 *
 * <p>Headings come from the poses rather than a hard-coded 180°, so the mirrored (blue) poses
 * face the blue flower. {@code directApproach} skips the control-point curve, which bows far
 * scoring-side of the flower and only makes sense for routes that approach it from the scoring
 * side; routes that start audience-side of the flower (the channel routes) drive straight in.
 */
public final class FlowerAudienceSub extends Submachine {

	public FlowerAudienceSub(AutoContext ctx, FlowerChopper flowerChopper, boolean directApproach) {
		super(
				"Flower",
				Arrays.asList(
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.TO_INTAKE,
										new FollowPathState(
												ctx,
												"GoToAudienceFlowerState",
												EndStrategy.NOT_FOLLOWING,
												start -> Paths.line(start, ctx.poses().audienceFlowerLeave)
														.linear(
																start.heading(),
																ctx.poses().audienceFlowerLeave.heading()))),
						new InstantState("ChopperDown", () -> flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION)),
						new WaitState("SettleChopper", 0.3),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.TO_INTAKE,
										new FollowPathState(
												ctx,
												"ToAudienceFlowerState",
												EndStrategy.NOT_FOLLOWING,
												start -> start.y() > 72 || directApproach
														? Paths.line(start, ctx.poses().audienceFlowerIntake1)
																.constant(ctx.poses().audienceFlowerIntake1.heading())
																.with(Constants.foresightConfig.maxPathSpeed.at(0.8))
														: Paths.curve(
																start,
																ctx.poses().firstFlowerControl1,
																ctx.poses().audienceFlowerIntake1)
																.linear(start, ctx.poses().audienceFlowerIntake1),
												0.3)),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.AT_INTAKE,
										new Submachine(
												"Wiggle",
												wiggle(ctx, "Wiggle1", ctx.poses().audienceFlowerIntake2),
												wiggle(ctx, "Wiggle2", ctx.poses().audienceFlowerIntake1),
												wiggle(ctx, "Wiggle3", ctx.poses().audienceFlowerIntake2),
												wiggle(ctx, "Wiggle4", ctx.poses().audienceFlowerIntake1))),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.FROM_INTAKE,
										new FollowPathState(
												ctx,
												"LeaveaudienceFlowerState",
												EndStrategy.NOT_FOLLOWING,
												start -> Paths.line(start, ctx.poses().audienceFlowerLeave)
														.constant(ctx.poses().audienceFlowerLeave.heading()))),
						new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION))));
	}

	private static State wiggle(AutoContext ctx, String name, Pose pose) {
		return new FollowPathState(
				ctx, name, EndStrategy.NOT_FOLLOWING, start -> Paths.line(start, pose).constant(pose.heading()), 0.3);
	}
}
