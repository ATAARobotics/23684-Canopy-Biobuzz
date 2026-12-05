package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.hardware.Servo;

public class RGBIndicatior extends Node {
	SafeDevice<Servo> rgbLeft;
	SafeDevice<Servo> rgbRight;

	public boolean autoMode = true;

	// Servo positions (0.0–1.0) for the two flash colors. TUNE THESE to match the indicator hardware:
	// redPosition is shown while the turret is stuck at a limit, blackPosition blinks in between.
	public double redPosition = 0.0;
	public double blackPosition = 1.0;
	// Flash frequency in Hz (full red→black→red cycles per second) while blocked.
	public double flashHz = 2.0;

	private double positionRight;
	private double positionLeft;

	double Ap = 0.622, Am = 0.388, f = 0.5;

	public RGBIndicatior(Orchestrator orchestrator, SafeDevice<Servo> rgbLeft, SafeDevice<Servo> rgbRight) {
		super(orchestrator);
		this.rgbLeft = rgbLeft;
		this.rgbRight = rgbRight;
	}

	@RunPeriodically
	private void Update() {
		// When the turret is pinned at a travel limit and cannot reach its target, flash red/black.
		boolean blocked = orchestrator
				.getLatestValue("turret/blockedAtLimit", Boolean.class)
				.orElse(false);
		if (blocked) {
			double seconds = System.nanoTime() / 1_000_000_000.0;
			boolean redPhase = ((int) Math.floor(seconds * 2 * flashHz)) % 2 == 0;
			positionLeft = redPhase ? redPosition : blackPosition;
			positionRight = redPhase ? redPosition : blackPosition;
		} else if (!autoMode) {
			int elementCount = orchestrator
					.getLatestValue("beamBrake/Game Object Count", Integer.class)
					.orElse(0);
			if (elementCount == 0) {
				positionRight = 0.277;
				positionLeft = 0.277;
			} else if (elementCount == 1) {
				positionRight = 0.333;
				positionLeft = 0.333;
			} else if (elementCount == 2) {
				positionRight = 0.388;
				positionLeft = 0.388;
			} else if (elementCount == 3) {
				positionRight = 0.5;
				positionLeft = 0.5;
			} else if (elementCount == 4) {
				positionRight = 0.611;
				positionLeft = 0.611;
			} else if (elementCount > 4) {
				positionRight = 1;
				positionLeft = 1;
			}
		} else {
			double seconds = System.nanoTime() / 1_000_000_000.0;
			boolean state = ((int) Math.floor(seconds * 2 * f)) % 2 == 0;
			positionLeft = state ? Ap : Am;
			positionRight = state ? Am : Ap;
		}

		rgbRight.run((s) -> s.setPosition(positionRight));
		rgbLeft.run((s) -> s.setPosition(positionLeft));
	}
}
