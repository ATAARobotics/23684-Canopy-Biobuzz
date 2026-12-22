package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import org.firstinspires.ftc.teamcode.Subsystems.BeamBreak;

@TeleOp(name = "Beam Brake Test Opmode", group = "Tests")
public class BeamBrakeTest extends SafeOpMode {
	@Override
	protected void onSafeInit() {
		orchestrator.registerNode(
				"beamBreak", new BeamBreak(orchestrator, safeMap.device(DigitalChannel.class, "beamBreak")));
	}

	@Override
	protected void onSafeLoop() {
		telemetry.addData(
				"pollen Count -> ",
				orchestrator
						.getLatestValue("beamBrake/Game Object Count", Integer.class)
						.orElse(0));

		telemetry.addData(
				"State -> ",
				orchestrator
						.getLatestValue("beamBrake/State", Boolean.class)
						.orElse(false));
		telemetry.update();
		orchestrator.publish("intake/power", 1.0);
	}
}
