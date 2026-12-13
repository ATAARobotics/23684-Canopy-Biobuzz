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

/** Drive to the audience-half flower, pause to let the intake grab it, then leave. */
public final class FlowerAudienceSub extends Submachine {

	public FlowerAudienceSub(
			AutoContext ctx,
			FlowerChopper flowerChopper,
			Intake intake,
			Gate gate,
			ShooterKicker shooterKicker,
			Elevator elevator) {
		super(
				"Flower",
				Arrays.asList(
						new FollowPathState(
								ctx,
								"GoToAudienceFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerLeave)
										.linear(start.heading(),Math.toRadians(180))),
						new FlowerChoperDownState(ctx, flowerChopper),
						new WaitState(0.3),
						new PowerOverrideState(
								ctx, "RunIntake", () -> intake.setPowerOverride(1.0), "intake/power", false),
						new PowerOverrideState(
								ctx, "RunTransferState", () -> elevator.setPowerOverride(1.0), "elevator/power", false),
						new FollowPathState(
								ctx,
								"ToAudienceFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start ->
								  Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2))),
						new FollowPathState(
								ctx,
								"Wiggle1",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle2",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle3",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle4",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle5",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle6",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle7",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake2)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"Wiggle8",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerIntake1)
										.constant(Math.toRadians(180))
										.with(Constants.foresightConfig.maxPathSpeed.at(0.2)),
								0.3),
						new FollowPathState(
								ctx,
								"LeaveScoringFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().scoringFlowerLeave)
										.constant(Math.toRadians(90))),
						new PowerOverrideState(
								ctx, "StopTransferState", () -> elevator.setPowerOverride(0.0), "elevator/power", true),
						new PowerOverrideState(
								ctx, "StopIntake", () -> intake.setPowerOverride(0.0), "intake/power", true),

						new FlowerChoperUpState(ctx, flowerChopper)));
	}
}
