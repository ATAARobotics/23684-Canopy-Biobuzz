package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Drive extends Node {

	// Counteracts imperfect strafing.
	private static final double STRAFE_SCALE = 1.1;
	// Scales rotation (right stick X) down.
	private static final double TURN_SCALE = 0.7;
	// Trigger readings below this are treated as zero for field-centric rotation.
	private static final double TRIGGER_DEADZONE = 0.05;

	private final SafeDevice<DcMotorEx> fl;
	private final SafeDevice<DcMotorEx> fr;
	private final SafeDevice<DcMotorEx> bl;
	private final SafeDevice<DcMotorEx> br;

	// Written from @SubscribedTo callbacks, read from the hardware loop on another thread. volatile
	// guarantees the loop always sees the latest published values.
	private volatile double headingRad = 0.0;
	private volatile boolean fieldCentric = true;

	public Drive(
			Orchestrator orchestrator,
			SafeDevice<DcMotorEx> frontLeft,
			SafeDevice<DcMotorEx> frontRight,
			SafeDevice<DcMotorEx> backLeft,
			SafeDevice<DcMotorEx> backRight) {
		super(orchestrator);
		this.fl = frontLeft;
		this.fr = frontRight;
		this.bl = backLeft;
		this.br = backRight;

		// Config writes have no slot, so each one replays in order instead of coalescing.
		fl.labels("write/drive").run(m -> m.setDirection(DcMotor.Direction.REVERSE));
		bl.labels("write/drive").run(m -> m.setDirection(DcMotor.Direction.REVERSE));
		fr.labels("write/drive").run(m -> m.setDirection(DcMotor.Direction.FORWARD));
		br.labels("write/drive").run(m -> m.setDirection(DcMotor.Direction.FORWARD));

		fl.labels("write/drive").run(m -> m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE));
		bl.labels("write/drive").run(m -> m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE));
		fr.labels("write/drive").run(m -> m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE));
		br.labels("write/drive").run(m -> m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE));
	}

	/** g1 X: toggle between field-centric and robot-centric driving. */
	@SubscribedTo(topic = "g1/x/rising")
	public void toggleFieldCentric() {
		fieldCentric = !fieldCentric;
	}

	/** Caches the follower's heading (CCW-positive radians) instead of polling it in the loop. */
	@SubscribedTo(topic = "robot/pose/headingRad")
	public void robotHeading(Double headingRad) {
		if (headingRad != null) {
			this.headingRad = headingRad;
		}
	}

	@RunPeriodically(hz = 50, hardware = true)
	public void drive() {
		double y = -orchestrator
				.getLatestValue("g1/left_stick_y", Float.class)
				.map(Float::doubleValue)
				.orElse(0.0);
		double x;
		double r;

		if (fieldCentric) {
			// Strafe comes from the right stick X.
			x = orchestrator
					.getLatestValue("g1/right_stick_x", Float.class)
					.map(Float::doubleValue)
					.orElse(0.0);
			// Rotation comes from the triggers: right minus left, each with a deadzone.
			double leftTrigger = deadzone(orchestrator
					.getLatestValue("g1/left_trigger", Float.class)
					.map(Float::doubleValue)
					.orElse(0.0));
			double rightTrigger = deadzone(orchestrator
					.getLatestValue("g1/right_trigger", Float.class)
					.map(Float::doubleValue)
					.orElse(0.0));
			r = -leftTrigger + rightTrigger;

			// Rotate the movement vector counter to the robot's heading so the stick is field-relative.
			double cos = Math.cos(-headingRad);
			double sin = Math.sin(-headingRad);
			double rotX = x * cos - y * sin;
			double rotY = x * sin + y * cos;
			x = rotX * STRAFE_SCALE;
			y = rotY;
		} else {
			// Original controls: left stick X strafes, right stick X rotates.
			x = orchestrator
					.getLatestValue("g1/left_stick_x", Float.class)
					.map(Float::doubleValue)
					.orElse(0.0) * STRAFE_SCALE;
			r = orchestrator
					.getLatestValue("g1/right_stick_x", Float.class)
					.map(Float::doubleValue)
					.orElse(0.0) * TURN_SCALE;
		}

		double pFL = y + x + r;
		double pFR = y - x - r;
		double pBL = y - x + r;
		double pBR = y + x - r;
		double max = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(r), 1);

		fl.labels("write/drive").slot("drive/fl").run(m -> m.setPower(pFL / max));
		fr.labels("write/drive").slot("drive/fr").run(m -> m.setPower(pFR / max));
		bl.labels("write/drive").slot("drive/bl").run(m -> m.setPower(pBL / max));
		br.labels("write/drive").slot("drive/br").run(m -> m.setPower(pBR / max));

		orchestrator.publish("drive/power/fl", pFL / max);
		orchestrator.publish("drive/power/fr", pFR / max);
		orchestrator.publish("drive/power/bl", pBL / max);
		orchestrator.publish("drive/power/br", pBR / max);
		orchestrator.publish("drive/fieldCentric", fieldCentric);
	}

	private static double deadzone(double value) {
		return Math.abs(value) < TRIGGER_DEADZONE ? 0.0 : value;
	}
}
