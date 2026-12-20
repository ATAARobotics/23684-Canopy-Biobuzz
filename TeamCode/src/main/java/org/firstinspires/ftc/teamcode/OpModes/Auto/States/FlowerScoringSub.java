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
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Open the chopper, drive to the scoring-half flower, wiggle between the two intake poses to
 * grab it, shoot, then drive away and close the chopper. Sequence and path timings are the
 * field-tuned flower routine, unchanged; the feed powers are the standardized phases (see
 * {@link FeedCoordinator}): pre-run on the way in, full power while wiggling, a gentle clear
 * only on the drive away. The shoot window stages and feeds explicitly, so nothing here has
 * to clear an override to let an auto-feed run.
 */
public final class FlowerScoringSub extends Submachine {

	public FlowerScoringSub(AutoContext ctx, FlowerChopper flowerChopper, Gate gate, ShooterKicker shooterKicker) {
		super(
				"Flower",
				Arrays.asList(
						new InstantState("ChopperDown", () -> flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION)),
						new WaitState("SettleChopper", 0.3),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.TO_INTAKE,
										new FollowPathState(
												ctx,
												"ToScoringFlowerState",
												EndStrategy.NOT_FOLLOWING,
												start -> start.y() > 72
														? Paths.line(start, ctx.poses().scoringFlowerIntake1)
																.constant(Math.toRadians(90))
																.with(Constants.foresightConfig.maxPathSpeed.at(0.8))
														: Paths.curve(
																start,
																ctx.poses().firstFlowerControl1,
																ctx.poses().scoringFlowerIntake1)
																.linear(start, ctx.poses().scoringFlowerIntake1),
												0.3)),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.AT_INTAKE,
										new Submachine(
												"Wiggle",
												wiggle(ctx, "Wiggle1", ctx.poses().scoringFlowerIntake2),
												wiggle(ctx, "Wiggle2", ctx.poses().scoringFlowerIntake1),
												wiggle(ctx, "Wiggle3", ctx.poses().scoringFlowerIntake2),
												wiggle(ctx, "Wiggle4", ctx.poses().scoringFlowerIntake1),
												wiggle(ctx, "Wiggle5", ctx.poses().scoringFlowerIntake2),
												wiggle(ctx, "Wiggle6", ctx.poses().scoringFlowerIntake1),
												wiggle(ctx, "Wiggle7", ctx.poses().scoringFlowerIntake2),
												wiggle(ctx, "Wiggle8", ctx.poses().scoringFlowerIntake1),
												new WaitState(0.4))),
						new ShootingSub(ctx, gate, shooterKicker, flowerChopper),
						ctx.feed()
								.hold(
										FeedCoordinator.Phase.FROM_INTAKE,
										new FollowPathState(
												ctx,
												"LeaveScoringFlowerState",
												EndStrategy.NOT_FOLLOWING,
												start -> Paths.line(start, ctx.poses().scoringFlowerLeave)
														.constant(Math.toRadians(90)))),
						new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION))));
	}

	private static State wiggle(AutoContext ctx, String name, Pose pose) {
		return new FollowPathState(
				ctx,
				name,
				EndStrategy.NOT_FOLLOWING,
				start -> Paths.line(start, pose)
						.constant(Math.toRadians(90))
						.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
				0.3);
	}
}
