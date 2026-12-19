package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

/** Tip detection tunables, edited live from the Panels Configurables dashboard; read on every vision event. */
@Configurable
public class TipDetectionConfig {

	// How long our alliance's same-side cluster must stay continuously visible (ms) before a tip is published.
	// A single fleeting or misread frame never confirms; 150 ms is about three frames at the vision poll rate.
	// 0 publishes on the first qualifying sighting.
	public static double confirmMs = 150.0;

	private TipDetectionConfig() {}
}
