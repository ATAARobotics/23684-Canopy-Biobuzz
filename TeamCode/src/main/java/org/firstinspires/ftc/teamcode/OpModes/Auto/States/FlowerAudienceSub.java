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
						new FlowerChoperDownState(ctx, flowerChopper),
						new WaitState(0.3),
						new PowerOverrideState(
								ctx, "RunIntake", () -> intake.setPowerOverride(1.0), "intake/power", false),
						new FollowPathState(
								ctx,
								"ToAudienceFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> start.y() > 72
										? Paths.line(start, ctx.poses().audienceFlowerIntake)
												.constant(Math.toRadians(90))
										: Paths.curve(start, ctx.poses().firstFlowerControl1, ctx.poses().audienceFlowerIntake)
												.linear(start, ctx.poses().audienceFlowerIntake)),
						new WaitState(1),
						new ShootState(ctx, gate, shooterKicker, "flowerShoot"),
						new ShootingSub(ctx, gate, shooterKicker, intake, elevator,flowerChopper),
						new FollowPathState(
								ctx,
								"LeaveAudienceFlowerState",
								EndStrategy.NOT_FOLLOWING,
								start -> Paths.line(start, ctx.poses().audienceFlowerLeave)
										.constant(Math.toRadians(90)))));
						new FlowerChoperUpState(ctx, flowerChopper);
	}
}
