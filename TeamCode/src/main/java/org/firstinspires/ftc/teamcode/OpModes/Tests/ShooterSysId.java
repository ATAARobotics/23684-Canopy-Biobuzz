package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

/**
 * SysId characterization for the shooter flywheel. Velocity is reported in RPM to match
 * {@link Shooter#RPM_CONVERSION}. The Shooter feedforward is added straight to motor power, so use
 * the duty-scaled ks/kv/ka (fit / average battery) for {@link Shooter#kV}/{@link Shooter#kS}/{@link Shooter#kA},
 * not the volt fit. Run with the wheel unloaded and clear of the hood, on a fresh battery.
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

	// Shooter profile: the shared SysIdConfig defaults (4 V ramp, 6 V for 0.4 s) only reach
	// ~1500 RPM on this flywheel, well below the 3100-3400 RPM operating band, and 1 s is not
	// long enough to coast down between segments. Ramp to 9 V (~3500 RPM with the current
	// feedforward) over 8 s, step at 12 V for 1.5 s to excite acceleration, coast 3 s.
	@Override
	protected double qsRampVolts() {
		return 9.0;
	}

	@Override
	protected double qsRampSec() {
		return 8.0;
	}

	@Override
	protected double stepVolts() {
		return 12.0;
	}

	@Override
	protected double stepSec() {
		return 1.5;
	}

	@Override
	protected double coastSec() {
		return 3.0;
	}
}
