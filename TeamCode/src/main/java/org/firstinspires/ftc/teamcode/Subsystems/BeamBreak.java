package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.hardware.DigitalChannel;

public class BeamBreak extends Node {

	// Declare the beam brake sensor
	private SafeDevice<DigitalChannel> beamBrake;

	// Counter and state variables
	private int objectCount = 0;
	private boolean previousState = true; // True means unbroken (default)

	private double timeStateChanged = 0;

	public BeamBreak(Orchestrator orchestrator, SafeDevice<DigitalChannel> beamBrake) {
		// Initialize the sensor from the hardware map
		// "beamBrake" must match the name configured on the Driver Station
		super(orchestrator);
		this.beamBrake = beamBrake;

		// Set the digital channel mode to INPUT to read data
		beamBrake.run(b -> b.setMode(DigitalChannel.Mode.INPUT));
	}

	@RunPeriodically(hz = 50)
	public void count() {
		// Read current sensor state:
		// true = beam unbroken, false = beam broken (object present)
		boolean currentState = beamBrake.raw().getState();
		boolean intakeRunningIn = true; // orchestrator.getLatestValue("intake/power", Double.class).orElse(0.0) != 0;
		// TeleOp-only node: the latched signal, as before the atRPM/isRPMEnough split.
		boolean atRPM = orchestrator
				.getLatestValue("shooter/isRPMEnough", Boolean.class)
				.orElse(false);

		// Detect transition: state changes from true (unbroken) to false (broken)
		if (intakeRunningIn && previousState && !currentState) {
			objectCount++;
		}

		if (atRPM) {
			objectCount = 0;
			timeStateChanged = System.currentTimeMillis();
		}

		if (currentState) {
			timeStateChanged = System.currentTimeMillis();
		}
		// Update the previous state for the next loop iteration
		previousState = currentState;
		orchestrator.publish("beamBrake/Game Object Count", objectCount);
		orchestrator.publish("beamBrake/State", currentState);
		orchestrator.publish("beamBrake/LastCutTime", System.currentTimeMillis() - timeStateChanged);
	}
}
