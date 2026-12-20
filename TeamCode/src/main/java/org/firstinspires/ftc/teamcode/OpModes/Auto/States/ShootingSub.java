package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Submachine;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/**
 * A full shoot of whatever is staged: close the chopper, run one shoot window. The window
 * stages, feeds, and idles the intake/elevator itself (see {@link ShootWindowSub} and
 * {@link FeedCoordinator}), so there is nothing for this sub to switch off afterwards.
 */
public final class ShootingSub extends Submachine {

	public ShootingSub(AutoContext ctx, Gate gate, ShooterKicker shooterKicker, FlowerChopper flowerChopper) {
		super(
				"Shooter",
				Arrays.asList(
						new InstantState("ChopperUp", () -> flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION)),
						new ShootWindowSub(ctx, gate, shooterKicker)));
	}
}
