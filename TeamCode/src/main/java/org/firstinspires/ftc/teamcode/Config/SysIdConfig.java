package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Tunables for the SysId characterization OpModes (Shooter SysId / Turret SysId), edited live from the
 * Panels Configurables dashboard. The routine runs four open-loop voltage segments and fits the DC-motor
 * model V = ks·sign(v) + kv·v + ka·a. Feed the reported ks/kv/ka into SimpleMotorFeedforward
 * (Shooter kV/kS/kA or TurretConfig ks/kv/ka).
 */
@Configurable
public class SysIdConfig {

	// Quasistatic ramp: peak voltage (V) and duration (s) per direction. Slow ramp → near-zero acceleration,
	// so this segment pins down ks (friction) and kv (velocity/back-EMF).
	public static double vMax = 4.0;
	public static double rampSec = 4.0;

	// Dynamic step: voltage (V) and duration (s) per direction. A hard step excites acceleration, so this
	// segment pins down ka (inertia).
	public static double vStep = 6.0;
	public static double stepSec = 0.4;

	// Rest before the first segment (s) and coast (0 V) between segments (s).
	public static double settleSec = 1.0;
	public static double coastSec = 1.0;

	private SysIdConfig() {}

	/** Clamp a value into [min, max]. */
	public static double clamp(double value, double min, double max) {
		return Math.max(min, Math.min(value, max));
	}
}
