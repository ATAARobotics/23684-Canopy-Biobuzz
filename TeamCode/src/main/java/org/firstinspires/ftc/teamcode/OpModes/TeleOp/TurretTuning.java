package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import com.aaravlabs.synapse.ftc.GamepadAdaptor;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.aaravlabs.synapse.ftc.SafeOpMode;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;
import org.firstinspires.ftc.teamcode.OpModes.Auto.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.AngleLockedTurret;
import org.firstinspires.ftc.teamcode.Subsystems.Beambreak;
import org.firstinspires.ftc.teamcode.Subsystems.BulkCache;
import org.firstinspires.ftc.teamcode.Subsystems.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Elevator;
import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;
import org.firstinspires.ftc.teamcode.Subsystems.Gate;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.MatchGate;
import org.firstinspires.ftc.teamcode.Subsystems.Pedro;
import org.firstinspires.ftc.teamcode.Subsystems.RGBIndicatior;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.ShooterKicker;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.PointOfInterest;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.VisionCameraPose;
import org.firstinspires.ftc.teamcode.Utils.Team;

/**
 * Turret tuning against a square-wave goal, with no vision or odometry. Every value is editable in Panels.
 * The goal steps between cycleBaseDeg and cycleTargetDeg every cycleHalfPeriodSec through the same controller
 * path as MainTeleOp.
 */
@Configurable
@TeleOp(name = "Turret Tuning", group = "Tests")
public class TurretTuning extends SafeOpMode {

	// Checks before running in TeleOp: full rotation of the turret to the limit should match the expected
	// limit, positive power must turn the turret clockwise (otherwise flip powerSign), and the angle should
	// increase clockwise (otherwise flip encoderReversed). These three are required for the shooter to
	// function in TeleOp.
	//
	// Gamepad 1: dpad left/right steps the aim offset in degrees and dpad up/down steps the lateral offset in cm,
	// 1.0 per press or 0.1 with left bumper held, y zeroes both, x toggles always-face, a pauses with the
	// turret at base, and b jumps to base.
	//
	// All gains at zero leave the turret still. The gain echo line shows what is loaded. Tune ks to break
	// static friction, kv for a smooth sweep, then ka only when movement during acceleration is poor. Use kp
	// to fix error, and kd only if it oscillates. Rarely touch ki.

	private static final long RENDER_PERIOD_NANOS = 100_000_000L; // ~10 Hz screen updates

	private Turret turret;
	private TuningCycle cycle;
	private JoinedTelemetry joinedTelemetry;
	private long lastRenderNanos;

	@Override
	protected void onSafeInit() {
		GamepadAdaptor.attach(orchestrator, gamepad1, "g1");

		joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

		// The tuner aims at a manual goal, so the alliance letter never selects a cell. Pass the default
		// through the shared Team util rather than reading a config switch.
		turret = new Turret(
				orchestrator,
				safeMap,
				safeMap.device(CRServo.class, "turretServo1"),
				safeMap.device(CRServo.class, "turretServo2"),
				safeMap.device(DcMotorEx.class, "intake"),
				null,
				"g1",
				Team.RED.allianceLetter());
		orchestrator.registerNode("turret", turret);

		cycle = new TuningCycle(orchestrator, turret);
		orchestrator.registerNode("tuningCycle", cycle);
	}

	@Override
	protected void onSafeLoop() {
		long now = System.nanoTime();
		if (now - lastRenderNanos < RENDER_PERIOD_NANOS) {
			return;
		}
		lastRenderNanos = now;

		joinedTelemetry.addData(
				"Turret tuning",
				String.format(
						Locale.US,
						"cycle  base %.0f°  target %.0f°  half-period %.1fs  [%s]",
						TurretConfig.cycleBaseDeg,
						TurretConfig.cycleTargetDeg,
						TurretConfig.cycleHalfPeriodSec,
						cycle.isRunning()
								? "RUNNING"
								: "PAUSED"));

		joinedTelemetry.addData("setpoint", turret.getSetpointDeg());
		joinedTelemetry.addData("current", turret.getAngleDeg());

		joinedTelemetry.addData(
				"  track",
				String.format(
						Locale.US,
						"goal %.1f°   setpoint %.1f° @ %.0f°/s   angle %.1f°   err %+.1f°",
						turret.getGoalDeg(),
						turret.getSetpointDeg(),
						turret.getSetpointVelocityDegPerSec(),
						turret.getAngleDeg(),
						turret.getErrorDeg()));
		joinedTelemetry.addData(
				"  volts",
				String.format(
						Locale.US,
						"ff %+.2fV   pid %+.2fV   total %+.2fV   battery %.1fV   power %+.2f",
						turret.getFfVolts(),
						turret.getPidVolts(),
						turret.getFfVolts() + turret.getPidVolts(),
						turret.getBatteryVoltage(),
						turret.getPower()));
		joinedTelemetry.addData(
				"  encoder",
				String.format(
						Locale.US,
						"%d counts   %.4f counts/deg (%.0f × %.0f/%.0f ÷ 360)   %.4f°/count",
						turret.getEncoderTicks(),
						TurretConfig.countsPerTurretDegree(),
						TurretConfig.encoderCountsPerRev,
						TurretConfig.turretGearTeeth,
						TurretConfig.encoderGearTeeth,
						TurretConfig.degreesPerCount()));
		joinedTelemetry.addData(
				"  last cycle",
				String.format(
						Locale.US,
						"peak err %.1f°  settle err %.1f°",
						turret.getLastCyclePeakErrorDeg(),
						turret.getLastCycleSettleErrorDeg()));
		joinedTelemetry.addData(
				"  offsets",
				String.format(
						Locale.US,
						"aim %+.1f°  lateral %+.1f cm",
						turret.getAimOffsetDeg(),
						turret.getLateralOffsetCm()));
		joinedTelemetry.addData(
				"  gains",
				String.format(
						Locale.US,
						"ks %.2f kv %.3f ka %.3f | kp %.2f ki %.3f kd %.3f",
						TurretConfig.ks,
						TurretConfig.kv,
						TurretConfig.ka,
						TurretConfig.kp,
						TurretConfig.ki,
						TurretConfig.kd));
		joinedTelemetry.update();
	}

	// Drives the square-wave goal; when paused (a/b), holds the turret at base.
	private static class TuningCycle extends Node {

		private final Turret turret;
		private volatile boolean running = true;
		private boolean atTarget;
		private long lastFlipNanos = System.nanoTime();

		TuningCycle(Orchestrator orchestrator, Turret turret) {
			super(orchestrator);
			this.turret = turret;
		}

		@RunPeriodically(hz = 50)
		public void tick() {
			double base = TurretConfig.cycleBaseDeg;
			if (!running) {
				atTarget = false;
				turret.setManualGoal(base);
				return;
			}
			double halfPeriod = Math.max(TurretConfig.cycleHalfPeriodSec, 0.05);
			double elapsedSec = (System.nanoTime() - lastFlipNanos) / 1e9;
			if (elapsedSec >= halfPeriod) {
				atTarget = !atTarget;
				lastFlipNanos = System.nanoTime();
			}
			// Read live each tick so Panels edits take effect mid-run.
			turret.setManualGoal(atTarget ? TurretConfig.cycleTargetDeg : base);
		}

		@SubscribedTo(topic = "g1/a/rising")
		public void toggleCycle() {
			running = !running;
			lastFlipNanos = System.nanoTime();
		}

		@SubscribedTo(topic = "g1/b/rising")
		public void baseNow() {
			running = false;
			atTarget = false;
			turret.setManualGoal(TurretConfig.cycleBaseDeg);
		}

		boolean isRunning() {
			return running;
		}
	}

    /**
     * Shared TeleOp base. RedTeleOp and BlueTeleOp supply the team and starting
     * pose. Everything else (drive, intake, shooter, turret, vision) is shared here.
     */
    public abstract static class MainTeleOp extends SafeOpMode {

        // Where the Hood is parked once the match gate releases hardware writes.
        private static final double HOOD_RELEASE_POSITION = 0.20;

        private SafeDevice<DcMotorEx> frontLeft;
        private SafeDevice<DcMotorEx> frontRight;
        private SafeDevice<DcMotorEx> backLeft;
        private SafeDevice<DcMotorEx> backRight;
        private SafeDevice<DcMotorEx> intake;
        private SafeDevice<DcMotorEx> elevator;
        private SafeDevice<DcMotorEx> shooter;
        private SafeDevice<DcMotorEx> shooterKicker;
        private SafeDevice<Servo> hoodServo;

        private BulkCache bulkCache;
        private Pedro pedro;
        private AprilTagVision vision;
        private Turret turret;
        private AngleLockedTurret angleLockedTurret;
        private Elevator elevatorNode;
        private Gate gate;
        private Hood hood;
        private Shooter shooterNode;
        private Intake intakeNode;
        private ShooterKicker shooterKickerNode;

        private RGBIndicatior rgbIndicatior;

        private FlowerChopper flowerChopper;

        // Which alliance this TeleOp is for (BLUE or RED).
        protected abstract Team getTeam();

        // Starting pose for this alliance's side of the field.
        protected abstract Pose getStartingPose();

        @Override
        protected void onSafeInit() {
            // The gate holds hardware actions before any other subsystem attempts to run.
            orchestrator.registerNode("matchGate", new MatchGate(orchestrator));
            bulkCache = new BulkCache(orchestrator, safeMap, BulkCache.Mode.AUTO);
            orchestrator.registerNode("bulkcache", bulkCache);

            frontLeft = safeMap.device(DcMotorEx.class, "frontLeft");
            frontRight = safeMap.device(DcMotorEx.class, "frontRight");
            backLeft = safeMap.device(DcMotorEx.class, "backLeft");
            backRight = safeMap.device(DcMotorEx.class, "backRight");
            intake = safeMap.device(DcMotorEx.class, "intake");
            elevator = safeMap.device(DcMotorEx.class, "elevator");
            shooter = safeMap.device(DcMotorEx.class, "pollenShooter");
            shooterKicker = safeMap.device(DcMotorEx.class, "shooterKicker");
            hoodServo = safeMap.device(Servo.class, "hoodServo");

            GamepadAdaptor.attach(orchestrator, gamepad1, "g1");
            GamepadAdaptor.attach(orchestrator, gamepad2, "g2");

            pedro = new Pedro(orchestrator, safeMap, getStartingPose());
            pedro.setStartPose(Poses.hasFinalPose() ? Poses.finalPose : getStartingPose());

            orchestrator.registerNode("pedro", pedro);

            VisionCameraPose cameraPose = new VisionCameraPose();
            PointOfInterest poi = new PointOfInterest("AIM");
            vision = new AprilTagVision(
                    orchestrator, safeMap.raw(), cameraPose, poi, getTeam().allianceLetter());
            orchestrator.registerNode("vision", vision);

            // Turret shares the intake motor as its encoder, as in MainAuto, and aims from the follower.
            // TurretConfig.useAngleLockedTurret swaps in the angle-locked band-aid instead.
            if (TurretConfig.useAngleLockedTurret) {
                angleLockedTurret = new AngleLockedTurret(
                        orchestrator,
                        safeMap,
                        safeMap.device(CRServo.class, "turretServo1"),
                        safeMap.device(CRServo.class, "turretServo2"),
                        intake,
                        pedro.follower(),
                        "g2",
                        getTeam().allianceLetter());
                orchestrator.registerNode("turret", angleLockedTurret);
            } else {
                turret = new Turret(
                        orchestrator,
                        safeMap,
                        safeMap.device(CRServo.class, "turretServo1"),
                        safeMap.device(CRServo.class, "turretServo2"),
                        intake,
                        pedro.follower(),
                        "g2",
                        getTeam().allianceLetter());
                orchestrator.registerNode("turret", turret);
            }

            orchestrator.registerNode("drive", new Drive(orchestrator, frontLeft, frontRight, backLeft, backRight));
            intakeNode = new Intake(orchestrator, intake);
            orchestrator.registerNode("intake", intakeNode);

            shooterNode = new Shooter(orchestrator, shooter, "g2");
            orchestrator.registerNode("shooter", shooterNode);
            shooterKickerNode = new ShooterKicker(orchestrator, shooterKicker);
            orchestrator.registerNode("shooterKicker", shooterKickerNode);
            hood = new Hood(orchestrator, hoodServo);
            orchestrator.registerNode("hood", hood);

            // The Hood sits at its default until the match gate releases hardware writes,
            // so nothing moves before the match timer starts.
            orchestrator.subscribe(MatchGate.HELD_TOPIC, Boolean.class, held -> {
                if (Boolean.FALSE.equals(held)) {
                    flowerChopper.SetPosition(FlowerChopper.CLOSED_POSITION);
                }
            });

            elevatorNode = new Elevator(orchestrator, elevator);
            orchestrator.registerNode("elevator", elevatorNode);

            gate = new Gate(orchestrator, safeMap.device(Servo.class, "gate"));
            orchestrator.registerNode("gate", gate);

            flowerChopper = new FlowerChopper(orchestrator,safeMap.device(Servo.class,"flowerChopper"));
            orchestrator.registerNode("flowerChoper", flowerChopper);
            orchestrator.registerNode("beamBreak", new Beambreak(orchestrator,safeMap.device(DigitalChannel.class,"beamBreak")));

            rgbIndicatior = new RGBIndicatior(orchestrator, safeMap.device(Servo.class,"rgbLeft"),safeMap.device(Servo.class,"rgbRight"));
            orchestrator.registerNode("RGBIndicator", rgbIndicatior);
            rgbIndicatior.autoMode = false;

            // Release every override position so teleop starts with the drivers in control. Each
            // subsystem already defaults to released, so this is defensive, but it keeps init from
            // depending on whatever a previous caller (e.g. Auto) may have latched.
            intakeNode.clearPowerOverride();
            elevatorNode.clearPowerOverride();
            shooterKickerNode.clearPowerOverride();
            gate.clearPowerOverride();
            hood.clearPowerOverride();
            if (turret != null) {
                turret.setManualGoal(null);
            }
            if (angleLockedTurret != null) {
                angleLockedTurret.setManualGoal(null);
            }
        }

        @Override
        protected void onSafeLoop() {
            telemetry.addData(
                    "Writes", orchestrator.hardware().isRestricted("write") ? "HELD, press share to release" : "GO");
            telemetry.addData(
                    "FL",
                    "%.2f",
                    orchestrator.getLatestValue("drive/power/fl", Double.class).orElse(0.0));
            telemetry.addData(
                    "FR",
                    "%.2f",
                    orchestrator.getLatestValue("drive/power/fr", Double.class).orElse(0.0));
            telemetry.addData(
                    "BL",
                    "%.2f",
                    orchestrator.getLatestValue("drive/power/bl", Double.class).orElse(0.0));
            telemetry.addData(
                    "BR",
                    "%.2f",
                    orchestrator.getLatestValue("drive/power/br", Double.class).orElse(0.0));
            telemetry.addData(
                    "Intake",
                    "%.2f",
                    orchestrator.getLatestValue("intake/power", Double.class).orElse(0.0));
            telemetry.addData("Gate", gate.isOpen() ? "OPEN" : "CLOSED");
            telemetry.addData("Alliance", getTeam());
            telemetry.addData(
                    "BulkCache",
                    "%d hub(s), %s mode",
                    orchestrator.getLatestValue("bulkcache/hubCount", Integer.class).orElse(0),
                    orchestrator.getLatestValue("bulkcache/mode", String.class).orElse("?"));
            telemetry.addData(
                    "Elevator",
                    "%.2f",
                    orchestrator.getLatestValue("elevator/power", Double.class).orElse(0.0));
            telemetry.addData(
                    "Shooter RPM",
                    "%.0f / %.0f",
                    orchestrator.getLatestValue("shooter/currentRPM", Double.class).orElse(0.0),
                    orchestrator.getLatestValue("shooter/targetRPM", Double.class).orElse(0.0));
            telemetry.addData(
                    "Kicker",
                    "%.2f",
                    orchestrator.getLatestValue("shooterKicker/power", Double.class).orElse(0.0));
            telemetry.addData(
                    "Hood",
                    "%.2f",
                    orchestrator.getLatestValue("hood/targetPosition", Double.class).orElse(0.0));

            telemetry.addData("FlowerChoper", orchestrator.getLatestValue("flowerChopper/position",Double.class).orElse(0.0));
            telemetry.addData("pollen Count -> ", orchestrator.getLatestValue("beamBreak/Game Object Count",Integer.class).orElse(0));
            vision.publishTelemetry(telemetry);

            if (turret != null) {
                turret.publishTelemetry(telemetry);
                if (TurretConfig.verboseTelemetry) {
                    turret.publishVerboseTelemetry(telemetry);
                }
            } else if (angleLockedTurret != null) {
                angleLockedTurret.publishTelemetry(telemetry);
                if (TurretConfig.verboseTelemetry) {
                    angleLockedTurret.publishVerboseTelemetry(telemetry);
                }
            }
            telemetry.update();
        }
    }
}
