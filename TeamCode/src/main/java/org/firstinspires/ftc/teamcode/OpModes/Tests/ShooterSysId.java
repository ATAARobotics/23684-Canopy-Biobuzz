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

	// Shooter profile, sized from a logged run of the old defaults: a 4 V ramp peaked at only
	// ~1070 RPM (implies ks ~1.5 V, kv ~0.0023 V/RPM, so ~4200-4500 RPM equilibrium at 12 V),
	// and the flywheel's long time constant (~2 s) means velocity lags a ramp by hundreds of
	// RPM. Ramp the full 12 V over 15 s so the quasistatic peak approaches 4000 RPM, and hold
	// the 12 V dynamic step for 8 s so it spins past 4000 RPM even starting from the reverse
	// coast. Fresh battery required: commanded volts above battery voltage clamp to full
	// power and bias the fit.
	@Override
	protected double qsRampVolts() {
		return 12.0;
	}

	@Override
	protected double qsRampSec() {
		return 15.0;
	}

	@Override
	protected double stepVolts() {
		return 12.0;
	}

	@Override
	protected double stepSec() {
		return 8.0;
	}

	@Override
	protected double coastSec() {
		return 3.0;
	}
}
