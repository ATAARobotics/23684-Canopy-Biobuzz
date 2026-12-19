package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import com.aaravlabs.safepedropathing.api.Paths;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.OpModes.Auto.States.FollowPathState.EndStrategy;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Drive to the audience-half flower, pause to let the intake grab it, then leave.
 * {@code directApproach} skips the control-point curve, which bows far north of the flower and
 * only makes sense for routes that approach it from the north.
 */
public final class FlowerAudienceSub extends Submachine {

	public FlowerAudienceSub(
			AutoContext ctx,
			FlowerChopper flowerChopper,
			Intake intake,
			Gate gate,
			ShooterKicker shooterKicker,
			Elevator elevator,
			boolean directApproach) {
		super(
				"Flower",
				Arrays.asList(
						new FollowPathState(
								ctx,
								"GoToAudienceFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerLeave)
										.linear(start.heading(), ctx.poses().audienceFlowerLeave.heading())),
						new InstantState("ChopperDown", () -> flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION)),
						new WaitState("SettleChopper", 0.3),
						new InstantState("RunIntake", () -> intake.setPowerOverride(1.0)),
						new InstantState("RunTransfer", () -> elevator.setPowerOverride(1.0)),
						new FollowPathState(
								ctx,
								"ToAudienceFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> start.y() > 72 || directApproach
										? Paths.line(start, ctx.poses().audienceFlowerIntake1)
												.constant(ctx.poses().audienceFlowerIntake1.heading())
												.with(Constants.foresightConfig.maxPathSpeed.at(0.8))
										: Paths.curve(start, ctx.poses().firstFlowerControl1, ctx.poses().audienceFlowerIntake1)
												.linear(start, ctx.poses().audienceFlowerIntake1),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle1",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(ctx.poses().audienceFlowerIntake2.heading()),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle2",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(ctx.poses().audienceFlowerIntake1.heading()),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle3",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(ctx.poses().audienceFlowerIntake2.heading()),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle4",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(ctx.poses().audienceFlowerIntake1.heading()),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle5",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(ctx.poses().audienceFlowerIntake2.heading()),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle6",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(ctx.poses().audienceFlowerIntake1.heading()),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle7",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(ctx.poses().audienceFlowerIntake2.heading()),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle8",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(ctx.poses().audienceFlowerIntake1.heading()),
								0.3),
						new WaitState(0.2),
						new InstantState("StopTransfer", () -> elevator.clearPowerOverride()),
						new FollowPathState(
								ctx,
								"LeaveaudienceFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerLeave)
										.constant(ctx.poses().audienceFlowerLeave.heading())),
						new InstantState("StopIntake", () -> intake.clearPowerOverride()),
						new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION))));
	}
}
