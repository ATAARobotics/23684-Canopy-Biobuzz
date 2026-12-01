package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;

/**
 * SysId characterization for the turret. Velocity is reported in deg/s (clockwise-positive) to match
 * {@link TurretConfig#countsPerTurretDegree()}, so the fitted ks/kv drop straight into
 * {@link TurretConfig#ks}/{@link TurretConfig#kv}. The turret is a position system, so ka is usually not
 * worth keeping. Start with the turret free to rotate and clear of its travel limits, on a fresh battery.
 */
@TeleOp(name = "Turret SysId", group = "Tests")
public class TurretSysId extends SysIdCharacterize {

	private SafeDevice<CRServo> turretServo1;
	private SafeDevice<CRServo> turretServo2;
	private SafeDevice<CRServo> turretServo3;
	private SafeDevice<DcMotorEx> encoder;

	private int lastTicks;
	private double lastNanos;
	private boolean haveLast;

	@Override
	protected void setup() {
		turretServo1 = safeMap.device(CRServo.class, "turretServo1");
		turretServo2 = safeMap.device(CRServo.class, "turretServo2");
		turretServo3 = safeMap.device(CRServo.class, "turretServo3");
		encoder = safeMap.device(DcMotorEx.class, "intake");
		// Match Turret: positive power turns the turret clockwise.
		turretServo1.run(m -> m.setDirection(DcMotor.Direction.REVERSE));
		turretServo2.run(m -> m.setDirection(DcMotor.Direction.REVERSE));
		turretServo3.run(m -> m.setDirection(DcMotor.Direction.REVERSE));
	}

	@Override
	protected String mechanismName() {
		return "turret";
	}

	@Override
	protected void applyPower(double power) {
		turretServo1.run(m -> m.setPower(power));
		turretServo2.run(m -> m.setPower(power));
		turretServo3.run(m -> m.setPower(power));
	}

	@Override
	protected double readPosition() {
		return readTicks();
	}

	@Override
	protected double readVelocity() {
		int ticks = readTicks();
		double now = System.nanoTime();
		if (!haveLast) {
			lastTicks = ticks;
			lastNanos = now;
			haveLast = true;
			return 0.0;
		}
		double dt = (now - lastNanos) * 1e-9;
		double dTicks = ticks - lastTicks;
		lastTicks = ticks;
		lastNanos = now;
		if (dt <= 1e-6) {
			return 0.0;
		}
		// Ticks/s → deg/s, clockwise-positive (matches the encoder sign convention).
		double sign = TurretConfig.encoderReversed ? -1.0 : 1.0;
		return sign * dTicks / dt / TurretConfig.countsPerTurretDegree();
	}

	@Override
	protected void cutPower() {
		turretServo1.run(m -> m.setPower(0.0));
		turretServo2.run(m -> m.setPower(0.0));
		turretServo3.run(m -> m.setPower(0.0));
	}

	private int readTicks() {
		try {
			return encoder.call(DcMotorEx::getCurrentPosition);
		} catch (Exception e) {
			orchestrator.warn("turret encoder read failed: " + e.getMessage());
			return lastTicks;
		}
	}
}