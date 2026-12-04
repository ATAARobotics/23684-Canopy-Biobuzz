package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeDevice;
import com.aaravlabs.synapse.ftc.SafeOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;

/**
 * Raw turret power test: g2 left stick up = +power, down = -power, nothing else. The angle reads
 * TurretConfig.startAngleDeg at power-on (0 = facing straight ahead), matching the main turret.
 */
@TeleOp(name = "Turret Power Test", group = "Tests")
public class TurretPowerTest extends SafeOpMode {

	private static final double DEADZONE = 0.05;

	private SafeDevice<CRServo> turretServo1;
	private SafeDevice<CRServo> turretServo2;
	private SafeDevice<DcMotorEx> encoder;

	private boolean zeroCaptured;
	private int zeroTicks;
	private int ticks;

	@Override
	protected void onSafeInit() {
		turretServo1 = safeMap.device(CRServo.class, "turretServo1");
		turretServo2 = safeMap.device(CRServo.class, "turretServo2");
		encoder = safeMap.device(DcMotorEx.class, "intake");

		turretServo1.run(
				(s) -> s.setDirection(
						TurretConfig.servo1Reversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		turretServo2.run(
				(s) -> s.setDirection(
						TurretConfig.servo2Reversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
		encoder.run(
				(m) -> m.setDirection(
						TurretConfig.encoderReversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD));
	}

	@Override
	protected void onSafeLoop() {
		double power = deadzone(-gamepad2.left_stick_y);
		turretServo1.run(m -> m.setPower(power));
		turretServo2.run(m -> m.setPower(power));

		ticks = readTicks();
		if (!zeroCaptured) {
			zeroTicks = ticks;
			zeroCaptured = true;
		}
		// Push the stick up: the angle must read positive and follow the turret's real motion. A
		// backwards sign means positive feedback in MainTeleOp. startAngleDeg shifts the zero so the
		// turret can be started at, say, 90° and still read 90°.
		double angleDeg = (ticks - zeroTicks) / TurretConfig.countsPerTurretDegree() + TurretConfig.startAngleDeg;

		telemetry.addData("Turret", "power %+.2f   angle %+.1f deg clockwise", power, angleDeg);
		telemetry.addData("Encoder", "%d counts from zero", ticks - zeroTicks);
		telemetry.addData("Encoder Direction", "encoderReversed %s", TurretConfig.encoderReversed ? "on" : "off");
		telemetry.update();
	}

	@Override
	protected void onSafeStop() {
		turretServo1.run(m -> m.setPower(0.0));
	}

	private int readTicks() {
		try {
			return encoder.call(DcMotorEx::getCurrentPosition);
		} catch (Exception e) {
			orchestrator.warn("turret encoder read failed: " + e.getMessage());
			return ticks;
		}
	}

	// Prevent stick drift or slight, accidental movements from moving the turret.
	private static double deadzone(double value) {
		return Math.abs(value) < DEADZONE ? 0.0 : value;
	}
}
