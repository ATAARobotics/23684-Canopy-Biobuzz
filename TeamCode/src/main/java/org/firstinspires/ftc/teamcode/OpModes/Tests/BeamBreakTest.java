package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.GamepadAdaptor;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.aaravlabs.synapse.ftc.SafeOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import org.firstinspires.ftc.teamcode.Subsystems.BeamBreak;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;

/**
 * Exercises the {@link BeamBreak} counter on the robot.
 *
 * <p>Drive the intake with gamepad 2's left stick (or left trigger) and the elevator with the right
 * stick, then watch the pollen count and beam status. Try the cases from the design:
 * <ul>
 *   <li>Intake forward: count climbs by one per pollen, beam flickers broken then clear.
 *   <li>Elevator reverse, intake idle: pollen pushed back to the beam (count holds), and out the
 *       mouth (count drops).
 *   <li>Intake forward and elevator reverse together: pollen jams in the beam (stays BROKEN, count
 *       holds) until one side wins.
 * </ul>
 */
@TeleOp(name = "Beam Break Test", group = "Tests")
public class BeamBreakTest extends SafeOpMode {

	private SafeDevice<DcMotorEx> intake;
	private SafeDevice<DcMotorEx> elevator;
	private BeamBreak beamBreak;

	@Override
	protected void onSafeInit() {
		GamepadAdaptor.attach(orchestrator, gamepad2, "g2");

		intake = safeMap.device(DcMotorEx.class, "intake");
		elevator = safeMap.device(DcMotorEx.class, "elevator");

		orchestrator.registerNode("intake", new Intake(orchestrator, intake));
		orchestrator.registerNode("elevator", new Elevator(orchestrator, elevator));

		beamBreak = new BeamBreak(orchestrator, safeMap.device(TouchSensor.class, "beamBreak"));
		orchestrator.registerNode("beamBreak", beamBreak);
	}

	@Override
	protected void onSafeLoop() {
		telemetry.addData("Pollen", beamBreak.getCount());
		telemetry.addData("Beam", beamBreak.isBroken() ? "BROKEN" : "CLEAR");
		telemetry.addData("Direction", beamBreak.directionName());
		telemetry.addData(
				"Intake power",
				"%.2f",
				orchestrator.getLatestValue("intake/power", Double.class).orElse(0.0));
		telemetry.addData(
				"Elevator power",
				"%.2f",
				orchestrator.getLatestValue("elevator/power", Double.class).orElse(0.0));
		telemetry.addData("Left stick", "intake (+ in / - out)");
		telemetry.addData("Right stick", "elevator (+ up / - down)");
		telemetry.update();
	}
}
