package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

/**
 * SysId characterization for the shooter flywheel. Velocity is reported in RPM to match
 * {@link Shooter#RPM_CONVERSION}, so the fitted kv/kS drop straight into {@link Shooter#kV}/{@link Shooter#kS}.
 * Run with the wheel unloaded and clear of the hood, on a fresh battery.
 */
@TeleOp(name = "Shooter SysId", group = "Tests")
public class ShooterSysId extends SysIdCharacterize {

	private SafeDevice<DcMotorEx> shooter;

	@Override
	protected void setup() {
		shooter = safeMap.device(DcMotorEx.class, "pollenShooter");
		// Match Shooter: positive power spins the wheel in its running direction.
		shooter.run(m -> m.setDirection(DcMotor.Direction.REVERSE));
	}

	@Override
	protected String mechanismName() {
		return "shooter";
	}

	@Override
	protected void applyPower(double power) {
		shooter.run(m -> m.setPower(power));
	}

	@Override
	protected double readPosition() {
		return shooter.raw().getCurrentPosition();
	}

	@Override
	protected double readVelocity() {
		// Ticks/s → RPM, same conversion the Shooter subsystem uses.
		return shooter.raw().getVelocity() * Shooter.RPM_CONVERSION;
	}

	@Override
	protected void cutPower() {
		shooter.run(m -> m.setPower(0.0));
	}
}
