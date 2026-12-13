package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;
import com.aaravlabs.autonomy.State;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;

/** A full shoot: spin up and fire, feed one through the elevator, then spin the shooter back down. */
public final class ShootingSub extends Submachine {

	double shootingWait = 0.2;

	public ShootingSub(
			AutoContext ctx,
			Gate gate,
			ShooterKicker shooterKicker,
			Intake intake,
			Elevator elevator,
			FlowerChopper flowerChopper,
			boolean flowerShooting) {
		super("Shooter", shooterState(ctx, gate, shooterKicker, intake, elevator, flowerChopper, flowerShooting));
	}

	private static List<State> shooterState(
			AutoContext ctx,
			Gate gate,
			ShooterKicker shooterKicker,
			Intake intake,
			Elevator elevator,
			FlowerChopper flowerChopper,
			boolean flowerShooting) {
		List<State> shoot = new ArrayList<>();
		shoot.add(new FlowerChoperUpState(ctx, flowerChopper));
		shoot.add(new AbstractState() {
			boolean end = false;

			@Override
			public void init() {
				setEndCondition(() -> end);
			}

			@Override
			public void loop() {
				gate.setPowerOverride(true);
				end = gate.isOpen();
			}
		});

		shoot.add(new ShootState(ctx, gate, shooterKicker, "shootingSub"));
		shoot.add(new PowerOverrideState(ctx, "RunIntake", () -> intake.setPowerOverride(0.0), "intake/power", true));
		shoot.add(new PowerOverrideState(
				ctx, "RunTransferState", () -> elevator.setPowerOverride(1.0), "elevator/power", false));
		if (flowerShooting) {
			shoot.add(new WaitState(1));
		} else {
			shoot.add(new WaitState(0.2));
		}
		shoot.add(new PowerOverrideState(
				ctx, "StopTransferState", () -> elevator.setPowerOverride(0.0), "elevator/power", true));
		shoot.add(new ShooterStopState(ctx, gate, shooterKicker));

		return shoot;
	}

	// 	Arrays.asList(
	// 			new FlowerChoperUpState(ctx, flowerChopper),
	// 						new AbstractState() {
	// 		boolean end = false;
	//
	// 		@Override
	// 		public void init() {
	// 			setEndCondition(() -> end);
	// 		}
	//
	// 		@Override
	// 		public void loop() {
	// 			gate.setPowerOverride(true);
	// 			end = gate.isOpen();
	// 		}
	// 	},
	// 			new ShootState(ctx, gate, shooterKicker, "shootingSub"),
	// 						new PowerOverrideState(
	// 			ctx, "RunIntake", () -> intake.setPowerOverride(0.0), "intake/power", true),
	// 			new PowerOverrideState(
	// 			ctx, "RunTransferState", () -> elevator.setPowerOverride(1.0), "elevator/power", false),
	// 			new WaitState(0.2),
	// 						new PowerOverrideState(
	// 			ctx, "StopTransferState", () -> elevator.setPowerOverride(0.0), "elevator/power", true),
	// 			new ShooterStopState(ctx, gate, shooterKicker)));
}
