package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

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

/** Drive to the scoring-half flower, pause to let the intake grab it, then leave. */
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
						new FlowerChoperDownState(ctx, flowerChopper),
						new WaitState(0.3),
						new PowerOverrideState(
								ctx, "RunIntake", () -> intake.setPowerOverride(1.0), "intake/power", false),
						new PowerOverrideState(
								ctx, "RunTransferState", () -> elevator.setPowerOverride(1.0), "elevator/power", false),
						new FollowPathState(
								ctx,
								"ToScoringFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> start.y() > 72
										? Paths.line(start, ctx.poses().scoringFlowerIntake1)
												.constant(Math.toRadians(90))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2))
										: Paths.curve(start, ctx.poses().firstFlowerControl1, ctx.poses().scoringFlowerIntake1)
												.linear(start, ctx.poses().scoringFlowerIntake1),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle1",
								EndStrategy.NOT_FOLLOWING,
								start ->
								 Paths.line(start, ctx.poses().scoringFlowerIntake2)
										.constant(Math.toRadians(90))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle2",
								EndStrategy.NOT_FOLLOWING,
								start ->
										Paths.line(start, ctx.poses().scoringFlowerIntake1)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle3",
								EndStrategy.NOT_FOLLOWING,
								start ->
										Paths.line(start, ctx.poses().scoringFlowerIntake2)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle4",
								EndStrategy.NOT_FOLLOWING,
								start ->
										Paths.line(start, ctx.poses().scoringFlowerIntake1)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle5",
								EndStrategy.NOT_FOLLOWING,
								start ->
										Paths.line(start, ctx.poses().scoringFlowerIntake2)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle6",
								EndStrategy.NOT_FOLLOWING,
								start ->
										Paths.line(start, ctx.poses().scoringFlowerIntake1)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle7",
								EndStrategy.NOT_FOLLOWING,
								start ->
										Paths.line(start, ctx.poses().scoringFlowerIntake2)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle8",
								EndStrategy.NOT_FOLLOWING,
								start ->
										Paths.line(start, ctx.poses().scoringFlowerIntake1)
												.constant(Math.toRadians(90))
												.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
//						new ShootState(ctx, gate, shooterKicker, "flowerShoot"),
						new PowerOverrideState(
								ctx, "StopTransferState", () -> elevator.setPowerOverride(0.0), "elevator/power", true),
						new ShootingSub(ctx, gate, shooterKicker, intake, elevator,flowerChopper, true),
						new FollowPathState(
								ctx,
								"LeaveScoringFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().scoringFlowerLeave)
										.constant(Math.toRadians(90))),
						new FlowerChoperUpState(ctx, flowerChopper)));
	}
}
