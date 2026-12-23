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
 * Open the chopper, run intake and transfer while driving to the scoring-half flower, wiggle
 * between the two intake poses to grab it, shoot the window, then leave and close the chopper.
 * Sequence and timings are staging's field-tuned flower routine, unchanged; mechanism on/off
 * steps are instant actions, and the pre-shoot transfer step clears the elevator override
 * (rather than latching 0.0) so the Elevator's auto-feed can run during the shoot window.
 */
public final class FlowerScoringSub extends Submachine {

	public FlowerScoringSub(
			AutoContext ctx,
			FlowerChopper flowerChopper,
			Intake intake,
			Gate gate,
			ShooterKicker shooterKicker,
			Elevator elevator) {
		super(
				"Flower",
				Arrays.asList(
						new InstantState("ChopperDown", () -> flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION)),
						new WaitState("SettleChopper", 0.3),
						new InstantState("RunIntake", () -> intake.setPowerOverride(1.0)),
						new InstantState("RunTransfer", () -> elevator.setPowerOverride(1.0)),
						new FollowPathState(
								ctx,
								"ToScoringFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> start.y() > 72
										? Paths.line(start, ctx.poses().scoringFlowerIntake1)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.8))
										: Paths.curve(start, ctx.poses().firstFlowerControl1, ctx.poses().scoringFlowerIntake1)
												.linear(start, ctx.poses().scoringFlowerIntake1),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle1",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().scoringFlowerIntake2)
										.constant(Math.toRadians(90))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle2",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().scoringFlowerIntake1)
										.constant(Math.toRadians(90))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						// 						new FollowPathState(

						// 								ctx,

						// 								"Wiggle3",

						// 								EndStrategy.NOT_FOLLOWING,

						// 								start -> Paths.line(start, ctx.poses().scoringFlowerIntake2)

						// 										.constant(Math.toRadians(90))

						// 										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),

						// 								0.3),

						// 						new FollowPathState(

						// 								ctx,

						// 								"Wiggle4",

						// 								EndStrategy.NOT_FOLLOWING,

						// 								start -> Paths.line(start, ctx.poses().scoringFlowerIntake1)

						// 										.constant(Math.toRadians(90))

						// 										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),

						// 								0.3),

						// 						new FollowPathState(

						// 								ctx,

						// 								"Wiggle5",

						// 								EndStrategy.NOT_FOLLOWING,

						// 								start -> Paths.line(start, ctx.poses().scoringFlowerIntake2)

						// 										.constant(Math.toRadians(90))

						// 										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),

						// 								0.3),

						// 						new FollowPathState(

						// 								ctx,

						// 								"Wiggle6",

						// 								EndStrategy.NOT_FOLLOWING,

						// 								start -> Paths.line(start, ctx.poses().scoringFlowerIntake1)

						// 										.constant(Math.toRadians(90))

						// 										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),

						// 								0.3),

						// 						new FollowPathState(

						// 								ctx,

						// 								"Wiggle7",

						// 								EndStrategy.NOT_FOLLOWING,

						// 								start -> Paths.line(start, ctx.poses().scoringFlowerIntake2)

						// 										.constant(Math.toRadians(90))

						// 										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),

						// 								0.3),

						// 						new FollowPathState(

						// 								ctx,

						// 								"Wiggle8",

						// 								EndStrategy.NOT_FOLLOWING,

						// 								start -> Paths.line(start, ctx.poses().scoringFlowerIntake1)

						// 										.constant(Math.toRadians(90))

						// 										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),

						// 								0.3),

						// 						new WaitState(0.3),

						new InstantState("StopTransfer", () -> elevator.clearPowerOverride()),
						new ShootingSub(ctx, gate, shooterKicker, intake, elevator, flowerChopper, true),
						new FollowPathState(
								ctx,
								"LeaveScoringFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().scoringFlowerLeave)
										.constant(Math.toRadians(90))),
						new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION))));
	}
}
