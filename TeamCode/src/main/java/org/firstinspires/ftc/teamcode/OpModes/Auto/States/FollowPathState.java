package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.safepedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.OpModes.Auto.Poses;

/**
 * Drives to a pose: builds a path from {@link AutoContext#lastPose()}, follows it, then advances the
 * cursor to the pose the path ended at. Reading the cursor from the path itself is what keeps it in
 * step with where the robot actually went.
 */
public final class FollowPathState extends AbstractState {

	/** Give-up bound for a path when no explicit timeout is supplied. */
	private static final double DEFAULT_TIMEOUT_SECONDS = 10.0;

	/** How a driving state decides it has arrived. */
	public enum EndStrategy {
		AT_PARAMETRIC_END,
		SETTLED,
		NOT_FOLLOWING
	}

	/** Builds the path from the pose the robot is at when the state starts. */
	@FunctionalInterface
	public interface PathFactory {
		Path build(Pose startPose);
	}

	private final AutoContext ctx;
	private final String stateName;
	private final EndStrategy strategy;
	private final PathFactory pathFactory;
	private final double timeoutSeconds;

	private final double speed;

	private Path path;

	public FollowPathState(AutoContext ctx, String stateName, EndStrategy strategy, PathFactory pathFactory) {
		this(ctx, stateName, strategy, pathFactory, DEFAULT_TIMEOUT_SECONDS);
	}

	public FollowPathState(
			AutoContext ctx, String stateName, EndStrategy strategy, PathFactory pathFactory, double timeoutSeconds) {
		this.ctx = ctx;
		this.stateName = stateName;
		this.strategy = strategy;
		this.pathFactory = pathFactory;
		this.timeoutSeconds = timeoutSeconds;
		this.speed = 1;
	}

	public FollowPathState(
			AutoContext ctx,
			String stateName,
			EndStrategy strategy,
			PathFactory pathFactory,
			double timeoutSeconds,
			double speed) {
		this.ctx = ctx;
		this.stateName = stateName;
		this.strategy = strategy;
		this.pathFactory = pathFactory;
		this.timeoutSeconds = timeoutSeconds;
		this.speed = speed;
	}

	@Override
	public void init() {
		path = pathFactory.build(ctx.lastPose());
		// Start the give-up bound here (not in the constructor) so a route built during Driver-Station
		// INIT doesn't burn the timeout before the robot moves. hasElapsed() stays false forever unless
		// started with a duration, which is what a pure timeout needs.
		startTimer(timeoutSeconds);
		// Timeout acts as an upper bound: end on whichever comes first, the real arrival condition or
		// the timer, so a nearly-over match still takes what we have.
		switch (strategy) {
			case AT_PARAMETRIC_END:
				setEndCondition(() -> timer().hasElapsed() || ctx.follower().atParametricEnd());
				break;
			case SETTLED:
				setEndCondition(() -> timer().hasElapsed() || ctx.settledAtEnd());
				break;
			case NOT_FOLLOWING:
				setEndCondition(() -> timer().hasElapsed() || !ctx.follower().following());
				break;
		}
		ctx.follower().follow(path);
	}

	@Override
	public void loop() {
		ctx.follower().update();
		ctx.logDriveTelemetry();
	}

	@Override
	public void stop() {
		ctx.advanceTo(path.endPose());
		ctx.follower().stop();
		// Record the exact final pose here; the last loop sample can lag the settled endpoint by a
		// tick. Using the follower's actual pose (not path.endPose()) keeps this correct even if the
		// routine is stopped mid-path.
		Poses.setFinalPose(ctx.follower().pose());
	}

	@Override
	public String name() {
		return stateName;
	}
}
