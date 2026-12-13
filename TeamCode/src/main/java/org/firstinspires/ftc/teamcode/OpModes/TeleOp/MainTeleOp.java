package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.aaravlabs.engram.recorder.EngramSession;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.ftc.GamepadAdaptor;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.aaravlabs.synapse.ftc.SafeOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import java.io.IOException;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;
import org.firstinspires.ftc.teamcode.OpModes.Auto.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.AngleLockedTurret;
import org.firstinspires.ftc.teamcode.Subsystems.BeamBreak;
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
import org.firstinspires.ftc.teamcode.Subsystems.TipDetection;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.PointOfInterest;
import org.firstinspires.ftc.teamcode.Subsystems.Vision.VisionCameraPose;
import org.firstinspires.ftc.teamcode.Utils.EngramSupport;
import org.firstinspires.ftc.teamcode.Utils.Team;

/**
 * Shared TeleOp base. RedTeleOp and BlueTeleOp supply the team and starting
 * pose. Everything else (drive, intake, shooter, turret, vision) is shared here.
 */
public abstract class MainTeleOp extends SafeOpMode {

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

	protected Pedro pedro;
	protected AprilTagVision vision;
	private TipDetection tipDetection;
	private Turret turret;
	private AngleLockedTurret angleLockedTurret;
	private Elevator elevatorNode;
	private Gate gate;
	protected Hood hood;
	private Shooter shooterNode;
	private Intake intakeNode;
	private ShooterKicker shooterKickerNode;

	private RGBIndicatior rgbIndicatior;

	private FlowerChopper flowerChopper;

	// Records every publish made through the orchestrator to a .engram file on the robot;
	// null when recording could not start (engramFailure then says why).
	private EngramSession engram;
	private String engramFailure;

	// Which alliance this TeleOp is for (BLUE or RED).
	protected abstract Team getTeam();

	// Starting pose for this alliance's side of the field.
	protected abstract Pose getStartingPose();

	@Override
	protected void onSafeInit() {
		// Start recording before anything registers, so even the match gate's first
		// publishes are captured. A storage failure must never keep the OpMode from
		// initializing, so recording degrades to off instead of throwing.
		try {
			engram = EngramSupport.start(this, orchestrator);
			orchestrator = engram.orchestrator();
		} catch (IOException e) {
			engramFailure = e.getMessage();
			orchestrator.warn("engram: could not start recording: " + e.getMessage());
		}

		// The gate holds hardware actions before any other subsystem attempts to run.
		orchestrator.registerNode("matchGate", new MatchGate(orchestrator));
		bulkCache = new BulkCache(orchestrator, safeMap, BulkCache.Mode.AUTO);
		orchestrator.registerNode("bulkCache", bulkCache);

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

		// g1 reset poses (audience/scoring/flower/parking), mirrored across both axes and heading for blue.
		boolean blue = getTeam().isBlue();
		pedro = new Pedro(
				orchestrator,
				safeMap,
				getStartingPose(),
				blue
						? Poses.mirror(FieldMap.RESET_AUDIENCE)
						: FieldMap.RESET_AUDIENCE,
				blue
						? Poses.mirror(FieldMap.RESET_SCORING)
						: FieldMap.RESET_SCORING,
				blue
						? Poses.mirror(FieldMap.RESET_FLOWER)
						: FieldMap.RESET_FLOWER,
				blue
						? Poses.mirror(FieldMap.RESET_PARKING)
						: FieldMap.RESET_PARKING);
		pedro.setStartPose(Poses.hasFinalPose() ? Poses.finalPose : getStartingPose());

		orchestrator.registerNode("pedro", pedro);

		VisionCameraPose cameraPose = new VisionCameraPose();
		PointOfInterest poi = new PointOfInterest("AIM");
		vision = new AprilTagVision(
				orchestrator, safeMap.raw(), cameraPose, poi, getTeam().allianceLetter());
		orchestrator.registerNode("vision", vision);

		// TipDetection subscribes to vision/targets and reads the pose from the same follower the turret uses.
		tipDetection = new TipDetection(orchestrator, pedro.follower());
		orchestrator.registerNode("tipDetection", tipDetection);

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

		flowerChopper = new FlowerChopper(orchestrator, safeMap.device(Servo.class, "flowerChopper"));
		orchestrator.registerNode("flowerChoper", flowerChopper);
		orchestrator.registerNode(
				"beamBreak", new BeamBreak(orchestrator, safeMap.device(DigitalChannel.class, "beamBreak")));

		rgbIndicatior = new RGBIndicatior(
				orchestrator, safeMap.device(Servo.class, "rgbLeft"), safeMap.device(Servo.class, "rgbRight"));
		orchestrator.registerNode("RGBIndicator", rgbIndicatior);
		rgbIndicatior.autoMode = false;

		// Release every override position so teleop starts with the drivers in control. Each
		// subsystem already defaults to released, so this is defensive, but it keeps init from
		// depending on whatever a previous caller (e.g. Auto) may have latched.
		intakeNode.clearPowerOverride();
		elevatorNode.clearPowerOverride();
		// 		shooterKickerNode.clearPowerOverride();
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
	protected void onSafeStart() {
		if (engram != null) {
			engram.markStart();
		}
	}

	@Override
	protected void onSafeStop() {
		// Writes LIFECYCLE_STOP and flushes before SafeOpMode closes the orchestrator.
		if (engram != null) {
			engram.close();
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
				orchestrator.getLatestValue("bulkCache/hubCount", Integer.class).orElse(0),
				orchestrator.getLatestValue("bulkCache/mode", String.class).orElse("?"));
		telemetry.addData(
				"Elevator",
				"%.2f",
				orchestrator.getLatestValue("elevator/power", Double.class).orElse(0.0));
		telemetry.addData(
				"Shooter RPM",
				"%.0f / target %.0f, autoTarget %s",
				orchestrator.getLatestValue("shooter/currentRPM", Double.class).orElse(0.0),
				orchestrator.getLatestValue("shooter/targetRPM", Double.class).orElse(0.0),
				orchestrator.getLatestValue("shooter/autoTarget", Boolean.class).orElse(false)
						? "ON"
						: "OFF");
		telemetry.addData(
				"Kicker",
				"%.2f",
				orchestrator.getLatestValue("shooterKicker/power", Double.class).orElse(0.0));
		telemetry.addData(
				"Hood",
				"%.2f",
				orchestrator.getLatestValue("hood/targetPosition", Double.class).orElse(0.0));

		telemetry.addData(
				"FlowerChoper",
				orchestrator
						.getLatestValue("flowerChopper/position", Double.class)
						.orElse(0.0));
		telemetry.addData(
				"pollen Count -> ",
				orchestrator
						.getLatestValue("beamBreak/Game Object Count", Integer.class)
						.orElse(0));
		vision.publishTelemetry(telemetry);
		tipDetection.publishTelemetry(telemetry);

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
		if (engramFailure != null) {
			telemetry.addData("Engram", "START FAILED: %s", engramFailure);
		} else if (engram != null) {
			telemetry.addData("Engram", engram.file().getName());
			if (!engram.stats().isHealthy()) {
				telemetry.addData("Engram", "unhealthy: %s", engram.stats().failureMessage());
			}
			if (engram.stats().unencodableValues() > 0) {
				telemetry.addData(
						"Engram", "%d value(s) had no codec", engram.stats().unencodableValues());
			}
		}

		telemetry.update();
	}
}
