package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.InstantState;
import com.aaravlabs.autonomy.Submachine;
import com.aaravlabs.autonomy.WaitState;
import java.util.Arrays;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;

/**
 * The feed branch of the shoot window: wait for the wheel to reach speed and settle, then run the
 * elevator while the gate is open for the feed dwell, so pollen actually moves through the open
 * gate before the window tears down. Runs in parallel with {@code SpinUp} (which issues the
 * spin-up command and holds the gate and kicker overrides), so the dwell starts counting from
 * spin-up-ready rather than from spin-up start -- a slow wheel extends the window instead of
 * truncating the feed.
 */
public final class FeedWindowSub extends Submachine {

	/** Minimum dwell at RPM with the gate open, before the window closes. */
	private static final double FEED_DWELL_SECONDS = 2.0;

	public FeedWindowSub(AutoContext ctx, Elevator elevator) {
		super(
				"FeedWindow",
				Arrays.asList(
						new WaitForShotState(ctx, "WaitAtRpm"),
						new InstantState(() -> elevator.setPowerOverride(0.65)),
						new WaitState("FeedDwell", FEED_DWELL_SECONDS)));
	}
}
