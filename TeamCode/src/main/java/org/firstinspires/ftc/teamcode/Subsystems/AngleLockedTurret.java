package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.control.controller.PIDController;
import com.aaravlabs.control.controller.ProfiledPIDController;
import com.aaravlabs.control.controller.SimpleMotorFeedforward;
import com.aaravlabs.control.trajectory.TrapezoidProfile;
import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.annotation.SubscribedTo;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.aaravlabs.synapse.ftc.SafeHardwareMap;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Config.FieldMap;
import org.firstinspires.ftc.teamcode.Config.TurretConfig;
import org.firstinspires.ftc.teamcode.Utils.Team;

/**
 * Aims Turret to a set angle on the pedropathing bearing system. for now, it will always face 90 degrees
 * Audience side and 180 on Scoring side to be a quick fix to our turret problems
 */

@Configurable
public class AngleLockedTurret extends Node {

    public static final String SOURCE_LOCALIZATION = "LOCALIZATION";
    public static final String SOURCE_MANUAL = "MANUAL";
    public static final String SOURCE_OFF = "OFF";

    private static final double LOOP_PERIOD_SEC = 0.00833333333;
    private static final double MIN_PROFILE_CONSTRAINT = 1e-3;
    // Stop pushing once the turret is this close to a limit.
    private static final double LIMIT_EPS_DEG = 0.5;
    // 25 ticks is 0.5 s at 50 Hz. The voltage read is the slow part.
    private static final int BATTERY_REFRESH_TICKS = 25;
    // Number of |error| samples behind the settle reading on the tuning screen.
    private static final int SETTLE_WINDOW_SAMPLES = 25;
    // While the turret is disabled (x), the owning gamepad's left stick X spins it directly. Full stick
    // (1.0) commands this fraction of power; centred (0.0) commands none.
    private static final double MANUAL_TURN_SCALE = 0.5;
    // Left stick X magnitude below this counts as centred, so drift doesn't creep the turret while disabled.
    private static final double MANUAL_TURN_DEADZONE = 0.05;
    // Only treat the turret as manually moved if it turned this many degrees while disabled.
    private static final double MANUAL_MOVE_DEADZONE_DEG = 2.0;

    private final SafeDevice<CRServo> turretServo1;
    private final SafeDevice<CRServo> turretServo2;
    private final SafeDevice<DcMotorEx> encoderMotor;
    private final SafeHardwareMap safeMap;
    // Null on the tuner: the tuning OpMode has no odometry.
    private final Follower follower;
    // Gamepad that owns the offsets and the enabled toggle: "g1" or "g2".
    private final String inputPrefix;
    // Alliance this turret aims for: 'B' or 'R'. Comes from the running OpMode's Team (getTeam().allianceLetter()),
    // so BlueTeleOp aims at the blue cell instead of a stale config default.
    private final char allianceLetter;

    // Angle when the turret was disabled; compared on re-enable to detect manual movement.
    private volatile double disabledAngle;

    private final ProfiledPIDController profiledPid;

    private final PIDController pidController;
    private final SimpleMotorFeedforward feedforward;
    private double constraintsV = -1.0;
    private double constraintsA = -1.0;
    private double prevSetpointVel;

    // Driver-set during a run. Instance state, not Panels statics, which outlive a match.
    private volatile double aimOffsetDeg;
    private volatile double lateralOffsetCm;
    private volatile boolean enabled = true;

    // Bench override: face this absolute angle instead of a cell.
    private volatile Double manualGoal;

    // Owning gamepad's left stick X (-1..1), read to spin the turret while it is disabled.
    private volatile double manualTurnInput;

    // Zero is captured on the first tick, when the turret faces straight ahead at init.
    private boolean zeroCaptured;
    private int zeroTicks;

    // Whether the previous tick had a target. Re-acquiring one re-seeds the profile.
    private boolean hadTarget;

    private int batteryTick;
    private double batteryVoltage = TurretConfig.nominalVoltage;

    // Latched when the goal changes, so the tuning screen reports the cycle that just finished.
    private final SettleWindow settleWindow = new SettleWindow();
    private boolean goalInitialized;
    private double lastGoal;
    private double cyclePeakErrorDeg;
    private volatile double lastCyclePeakErrorDeg;
    private volatile double lastCycleSettleErrorDeg;

    // Loop state snapshots published for telemetry and read by the getters.
    private volatile double angleDeg;
    private volatile double aimDeg;
    private volatile double goalDeg;
    private volatile double errorDeg;
    private volatile double setpointDeg;
    private volatile double setpointVelDegPerSec;
    private volatile double ffVolts;
    private volatile double pidVolts;
    private volatile double power;
    private volatile boolean atLimit;
    private volatile int encoderTicks;
    private volatile String source = SOURCE_OFF;
    private volatile String targetName = "—";

    public AngleLockedTurret(
            Orchestrator orchestrator,
            SafeHardwareMap safeMap,
            SafeDevice<CRServo> turretServo1,
            SafeDevice<CRServo> turretServo2,
            SafeDevice<DcMotorEx> encoderMotor,
            Follower follower,
            String inputPrefix,
            char allianceLetter) {
        super(orchestrator);
        this.safeMap = safeMap;
        this.turretServo1 = turretServo1;
        this.turretServo2 = turretServo2;
        this.encoderMotor = encoderMotor;
        this.follower = follower;
        this.inputPrefix = inputPrefix;
        this.allianceLetter = allianceLetter;


        turretServo1.run((s)-> s.setDirection(DcMotorSimple.Direction.REVERSE));
        turretServo2.run((s)-> s.setDirection(DcMotorSimple.Direction.REVERSE));

        this.profiledPid = new ProfiledPIDController(
                0.0,
                0.0,
                0.0,
                new TrapezoidProfile.Constraints(
                        Math.max(TurretConfig.maxVelocityDegPerSec, MIN_PROFILE_CONSTRAINT),
                        Math.max(TurretConfig.maxAccelerationDegPerSec2, MIN_PROFILE_CONSTRAINT)),
                LOOP_PERIOD_SEC);
        this.pidController = new PIDController(0.0,0.0,0.0);
        this.feedforward = new SimpleMotorFeedforward(0.0, 0.0, 0.0, LOOP_PERIOD_SEC);
    }

    private Pose fakeFollower(){
        if (fieldHalf().equals("AUDIENCE")){
            return new Pose(FieldMap.RED_AUDIENCE_X,6.45,follower.pose().heading());
        }else if (fieldHalf().equals("SCORING")){
            return new Pose(FieldMap.RED_AUDIENCE_X,132.9,follower.pose().heading());
        }
        return new Pose(0,0,0);
    }

    @RunPeriodically(hz = 120, hardware = true)
    public void controlLoop() {
        double angle = measureAngle();

        Aim aim = computeAim();
        boolean hasTarget = aim != null;
        double goal = hasTarget ? track(angle, aim) : holdPosition(angle);
        hadTarget = hasTarget;
        if (hasTarget) {
            recordCycle(goal);
        }

        refreshBattery();
        double commandedVolts = ffVolts + pidVolts;

        double power;
        atLimit = false;
        if (enabled) {
            power = hasTarget ? toPower(commandedVolts) : 0.0;

            // Test the commanded volts, not the servo power. toPower() applies TurretConfig.powerSign, so positive
            // volts raise the angle under either sign. The power sign only agrees with the volts when powerSign is
            // +1. Inverted, this check would cut the volts that back the turret off a limit, and it would latch at
            // the travel end.
            if (angle >= TurretConfig.maxAngleDeg - LIMIT_EPS_DEG && commandedVolts > 0.0) {
                power = 0.0;
                atLimit = true;
            } else if (angle <= TurretConfig.minAngleDeg + LIMIT_EPS_DEG && commandedVolts < 0.0) {
                power = 0.0;
                atLimit = true;
            }
        } else {
            // Disabled: the left stick X spins the turret directly (full stick → MANUAL_TURN_SCALE). Still honour
            // the travel limits, using the direction the commanded power actually drives the angle:
            // power * powerSign > 0 raises it (positive volts raise the angle, volts = power · battery / powerSign).
            power = MANUAL_TURN_SCALE * manualTurnInput;
            double angleDirection = power;
            if (angle >= TurretConfig.maxAngleDeg - LIMIT_EPS_DEG && angleDirection > 0.0) {
                power = 0.0;
                atLimit = true;
            } else if (angle <= TurretConfig.minAngleDeg + LIMIT_EPS_DEG && angleDirection < 0.0) {
                power = 0.0;
                atLimit = true;
            }
        }
        boolean held = orchestrator.hardware().isRestricted("write");

        if (!held) {
            turretServo1.raw().setPower(power);
            turretServo2.raw().setPower(power);
        }

        publish(angle, goal, aim, power);
    }

    // Encoder ticks since the zero taken on the first tick, in degrees, plus the configured start angle.
    // The first-tick zero is captured at the physical power-on position; startAngleDeg (0 = straight ahead)
    // shifts the reported angle so the turret can be started at, say, 90° and still read 90°.
    private double measureAngle() {
        int ticks = encoderMotor.raw().getCurrentPosition();
        if (!zeroCaptured) {
            zeroTicks = ticks;
            zeroCaptured = true;
        }
        encoderTicks = ticks - zeroTicks;
        return encoderTicks / TurretConfig.countsPerTurretDegree() + TurretConfig.startAngleDeg;
    }

    // Nothing to aim at: hold still and re-seed the profile. Without this, the next target would start
    // from a stale setpoint.
    private double holdPosition(double angle) {
        profiledPid.reset(angle);
        pidController.reset();
        prevSetpointVel = 0.0;
        ffVolts = 0.0;
        pidVolts = 0.0;
        setpointDeg = angle;
        setpointVelDegPerSec = 0.0;
        errorDeg = 0.0;
        return angle;
    }

    // Pick the goal inside the travel range, then advance the trapezoid profile and the PID by one tick.
    // Re-seed from the measurement on the first tick and whenever a target is re-acquired.
    private double track(double angle, Aim aim) {
        double goal = selectGoal(aim.angleDeg, angle);
        if (!goalInitialized || !hadTarget) {
            profiledPid.reset(angle);
            pidController.reset();
            prevSetpointVel = 0.0;
        }
        refreshController();
        profiledPid.setGoal(goal);
//        pidVolts = profiledPid.calculate(angle);
        pidVolts = pidController.calculate(angle,goal);
        TrapezoidProfile.State setpoint = profiledPid.getSetpoint();
        ffVolts = feedforward.calculate(prevSetpointVel, setpoint.velocity);
        prevSetpointVel = setpoint.velocity;
        setpointDeg = setpoint.position;
        setpointVelDegPerSec = setpoint.velocity;
        errorDeg = profiledPid.getPositionError();
        return goal;
    }

    private double toPower(double volts) {
        double power = volts / Math.max(batteryVoltage, 1e-6);
        return clamp(power, -1.0, 1.0);
    }

    private void refreshBattery() {
        batteryTick--;
        if (batteryTick <= 0) {
            batteryTick = BATTERY_REFRESH_TICKS;
            batteryVoltage = Math.abs(readBatteryVoltage());
        }
    }

    // Keep the peak and settle error of this cycle until the goal moves on.
    private void recordCycle(double goal) {
        double absError = Math.abs(errorDeg);
        if (absError > cyclePeakErrorDeg) {
            cyclePeakErrorDeg = absError;
        }
        settleWindow.add(absError);

        if (!goalInitialized) {
            lastGoal = goal;
            goalInitialized = true;
        } else if (Math.abs(goal - lastGoal) > 1e-6) {
            lastCyclePeakErrorDeg = cyclePeakErrorDeg;
            lastCycleSettleErrorDeg = settleWindow.mean();
            cyclePeakErrorDeg = 0.0;
            lastGoal = goal;
        }
    }

    private void publish(double angle, double goal, Aim aim, double servoPower) {
        boolean hasTarget = aim != null;

        source = hasTarget && enabled ? aim.source : SOURCE_OFF;
        targetName = hasTarget ? aim.targetName : "—";
        angleDeg = angle;
        aimDeg = hasTarget ? aim.angleDeg : angle;
        goalDeg = goal;
        power = servoPower;

        orchestrator.publish("turret/angle", angle);
        orchestrator.publish("turret/goal", goal);
        orchestrator.publish("turret/error", errorDeg);
        orchestrator.publish("turret/ffVolts", ffVolts);
        orchestrator.publish("turret/pidVolts", pidVolts);
        orchestrator.publish("turret/power", servoPower);
        orchestrator.publish("turret/source", source);
        orchestrator.publish("turret/targetName", targetName);
        orchestrator.publish("turret/offsetAimDeg", aimOffsetDeg);
        orchestrator.publish("turret/offsetLateralCm", lateralOffsetCm);
        orchestrator.publish("turret/atLimit", atLimit);
        orchestrator.publish("turret/enabled", enabled);
    }

    // ── aiming ────────────────────────────────────────────────────────────────────

    /** What the turret should be facing this tick. */
    private static final class Aim {
        // Absolute turret angle in degrees clockwise from the robot's forward, the same frame as the measured
        // angle. Adding the current angle here would make the goal chase the turret.
        final double angleDeg;
        final String source;
        final String targetName;

        Aim(double angleDeg, String source, String targetName) {
            this.angleDeg = angleDeg;
            this.source = source;
            this.targetName = targetName;
        }
    }

    // Absolute turret angle to aim at, or null when there is nothing to aim at.
    private Aim computeAim() {
        Double manual = manualGoal;
        if (manual != null) {
            // The bench override is an absolute angle, so the lateral offset has no range to scale against.
            // Only the aim offset applies.
            return new Aim(manual + aimOffsetDeg, SOURCE_MANUAL, String.format(Locale.US, "MANUAL(%.1f)", manual));
        }

        double[] cell = cellPosition();
        //Pose pose = follower == null ? null : follower.pose();
        Pose pose = allianceLetter == 'B' ? new Pose(FieldMap.mirror(fakeFollower().x()),fakeFollower().y(),fakeFollower().heading()) : fakeFollower();
        // Apply the turret pivot offset in the robot's local frame. The old code called pose.plus(...) and
        // threw the result away, so offsetX/offsetY were never applied and the aim was off by the pivot.
        pose = pose.compose(new Pose(TurretConfig.offsetX, TurretConfig.offsetY, 0.0));
        if (cell != null && pose != null) {
            double dx = cell[0] - pose.x();
            double dy = cell[1] - pose.y();
            // Pedro's heading grows counter-clockwise and ours clockwise, so heading − cell azimuth gives the
            // absolute turret angle. The current angle must not be added.
            double bearing = wrapDeg(Math.toDegrees(pose.heading() - Math.atan2(dy, dx)));
            double rangeCm = Math.hypot(dx, dy) * 2.54;
            return new Aim(
                    bearing + aimOffsetDeg + lateralShift(rangeCm),
                    SOURCE_LOCALIZATION,
                    String.format(Locale.US, "CELL(%.1f, %.1f)", cell[0], cell[1]));
        }
        return null;
    }

    // Extra angle for a shooter that sits off the turret axis: the lateral offset seen from the target's range.
    // Positive moves the aim right of the target.
    private double lateralShift(double rangeCm) {
        if (rangeCm <= 1e-6) {
            return 0.0;
        }
        return Math.toDegrees(Math.atan2(lateralOffsetCm, rangeCm));
    }

    // "SCORING" or "AUDIENCE" for the half of the field the robot is on, or null if unknown.
    private String fieldHalf() {
        if (follower == null) {
            return null;
        }
        Pose pose = follower.pose();
        if (pose == null) {
            return null;
        }
        return pose.y() > TurretConfig.halfSplitY ? "SCORING" : "AUDIENCE";
    }

    // Fixed field position of our HIVE cell, in PedroPathing inches, or null if unknown.
    private double[] cellPosition() {
        String half = fieldHalf();
        if (half == null) {
            return null;
        }
        FieldMap.Cluster cell = FieldMap.forCell(allianceLetter == 'B', "SCORING".equals(half));
        return new double[] {cell.x, cell.y};
    }

    // Of the wanted angle and ± a whole turn, pick the copy inside the travel range closest to the current
    // angle, so a small correction is not sent the long way round. In the dead band of 360 − (max − min)
    // degrees (69° at the current limits), no copy fits. This clamps to the nearest end, so the turret gets
    // as close to the target as the mechanics allow.
    private static double selectGoal(double angleWanted, double currentAngle) {
        double min = TurretConfig.minAngleDeg;
        double max = TurretConfig.maxAngleDeg;
        double best = clamp(angleWanted, min, max);
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int k = -1; k <= 1; k++) {
            double candidate = angleWanted + 360.0 * k;
            if (candidate < min || candidate > max) {
                continue;
            }
            double distance = Math.abs(candidate - currentAngle);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = candidate;
            }
        }
        return best;
    }

    // ── gamepad ───────────────────────────────────────────────────────────────────
    // Dpad left/right trims the aim angle, y zeroes the offsets, and x toggles the turret. While the turret
    // is disabled, the left stick X spins it directly. There are two handlers per button because each gamepad
    // has its own topic prefix. The guard picks ours.

    @SubscribedTo(topic = "g1/dpad_left/rising")
    public void g1DpadLeft() {
        if ("g1".equals(inputPrefix)) {
            nudgeAim(-1.0);
        }
    }

    @SubscribedTo(topic = "g2/dpad_left/rising")
    public void g2DpadLeft() {
        if ("g2".equals(inputPrefix)) {
            nudgeAim(-0.5);
        }
    }

    @SubscribedTo(topic = "g1/dpad_right/rising")
    public void g1DpadRight() {
        if ("g1".equals(inputPrefix)) {
            nudgeAim(1.0);
        }
    }

    @SubscribedTo(topic = "g2/dpad_right/rising")
    public void g2DpadRight() {
        if ("g2".equals(inputPrefix)) {
            nudgeAim(0.5);
        }
    }

    // One degree per press, or a tenth of a degree while the left bumper is held.
    private double stepSize() {
        boolean bumper = orchestrator
                .getLatestValue(inputPrefix + "/left_bumper", Boolean.class)
                .orElse(false);
        return bumper ? 0.1 : 1.0;
    }

    @SubscribedTo(topic = "g1/dpad_up/rising")
    public void g1DpadUp() {
        if ("g1".equals(inputPrefix)) {
            nudgeLateral(1.0);
        }
    }

    @SubscribedTo(topic = "g1/dpad_down/rising")
    public void g1DpadDown() {
        if ("g1".equals(inputPrefix)) {
            nudgeLateral(-1.0);
        }
    }

    @SubscribedTo(topic = "g1/y/rising")
    public void g1ZeroOffsets() {
        if ("g1".equals(inputPrefix)) {
            aimOffsetDeg = 0.0;
            lateralOffsetCm = 0.0;
        }
    }

    @SubscribedTo(topic = "g2/y/rising")
    public void g2ZeroOffsets() {
        if ("g2".equals(inputPrefix)) {
            aimOffsetDeg = 0.0;
            lateralOffsetCm = 0.0;
        }
    }

    @SubscribedTo(topic = "g1/x/rising")
    public void g1ToggleEnabled() {
        if ("g1".equals(inputPrefix)) {
            toggleEnabled();
        }
    }

    @SubscribedTo(topic = "g2/x/rising")
    public void g2ToggleEnabled() {
        if ("g2".equals(inputPrefix)) {
            toggleEnabled();
        }
    }

    @SubscribedTo(topic = "g2/b/rising")
    public void g2B() {
        if ("g2".equals(inputPrefix) && !enabled) {
            // Re-enable. If the turret was turned by hand past the deadzone, shift the aim so it holds where it
            // was left instead of snapping back. Use the target, not the disable-time angle: the robot keeps
            // moving while disabled, so the target drifts away from where the turret was parked.
            double moved = wrapDeg(angleDeg - disabledAngle);
            if (Math.abs(moved) > MANUAL_MOVE_DEADZONE_DEG) {
                aimOffsetDeg += wrapDeg(angleDeg - aimDeg);
            }
            enabled = true;
        }
    }

    private void toggleEnabled() {
        if (enabled) {
            disabledAngle = angleDeg;
            enabled = false;
        } else {
            enabled = true;
        }
    }

    @SubscribedTo(topic = "g2/left_stick_x")
    public void g2LeftStickX(Float stickX) {
        if ("g2".equals(inputPrefix)) {
            double raw = stickX != null ? stickX : 0.0;
            // Deadzone: ignore tiny deflections so stick drift doesn't spin the disabled turret.
            manualTurnInput = Math.abs(raw) < MANUAL_TURN_DEADZONE ? 0.0 : raw;
        }
    }

    private void nudgeAim(double direction) {
        aimOffsetDeg += direction * stepSize();
    }

    private void nudgeLateral(double direction) {
        lateralOffsetCm += direction * stepSize();
    }

    // ── helpers ───────────────────────────────────────────────────────────────────

    // Push the live Panels gains and limits into the controller so edits land immediately.
    private void refreshController() {
        profiledPid.setPID(nonNegative(TurretConfig.kp), nonNegative(TurretConfig.ki), nonNegative(TurretConfig.kd));
        profiledPid.setIZone(Math.max(TurretConfig.iZone, 0.0));
        profiledPid.setIntegratorRange(TurretConfig.integratorMin, TurretConfig.integratorMax);
        profiledPid.setTolerance(Math.max(TurretConfig.positionToleranceDeg, 0.0));

        pidController.setPID(nonNegative(TurretConfig.kp), nonNegative(TurretConfig.ki), nonNegative(TurretConfig.kd));

        double v = Math.max(TurretConfig.maxVelocityDegPerSec, MIN_PROFILE_CONSTRAINT);
        double a = Math.max(TurretConfig.maxAccelerationDegPerSec2, MIN_PROFILE_CONSTRAINT);
        if (v != constraintsV || a != constraintsA) {
            profiledPid.setConstraints(new TrapezoidProfile.Constraints(v, a));
            constraintsV = v;
            constraintsA = a;
        }

        feedforward.setKs(TurretConfig.ks);
        feedforward.setKv(nonNegative(TurretConfig.kv));
        feedforward.setKa(nonNegative(TurretConfig.ka));
    }

    // First positive reading on the bus, or the configured nominal voltage if none are.
    private double readBatteryVoltage() {
        try {
            for (VoltageSensor sensor : safeMap.raw().getAll(VoltageSensor.class)) {
                double volts = sensor.getVoltage();
                if (volts > 0.0) {
                    return volts;
                }
            }
        } catch (Exception e) {
            orchestrator.warn("battery voltage read failed: " + e.getMessage());
        }
        return TurretConfig.nominalVoltage > 0.0 ? TurretConfig.nominalVoltage : 12.0;
    }

    private static double nonNegative(double value) {
        return Double.isNaN(value) ? 0.0 : Math.max(value, 0.0);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(value, max));
    }

    private static double wrapDeg(double degrees) {
        double d = degrees % 360.0;
        if (d > 180.0) {
            d -= 360.0;
        } else if (d <= -180.0) {
            d += 360.0;
        }
        return d;
    }

    // ── tuning & telemetry ────────────────────────────────────────────────────

    /** Bench override: face this absolute angle instead of a cell. Null returns to the cells. */
    public void setManualGoal(Double goal) {
        manualGoal = goal;
    }

    public double getAngleDeg() {
        return angleDeg;
    }

    public double getAimDeg() {
        return aimDeg;
    }

    public double getGoalDeg() {
        return goalDeg;
    }

    public double getSetpointDeg() {
        return setpointDeg;
    }

    public double getSetpointVelocityDegPerSec() {
        return setpointVelDegPerSec;
    }

    public double getErrorDeg() {
        return errorDeg;
    }

    public double getFfVolts() {
        return ffVolts;
    }

    public double getPidVolts() {
        return pidVolts;
    }

    public double getPower() {
        return power;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    public int getEncoderTicks() {
        return encoderTicks;
    }

    public double getLastCyclePeakErrorDeg() {
        return lastCyclePeakErrorDeg;
    }

    public double getLastCycleSettleErrorDeg() {
        return lastCycleSettleErrorDeg;
    }

    public double getAimOffsetDeg() {
        return aimOffsetDeg;
    }

    public double getLateralOffsetCm() {
        return lateralOffsetCm;
    }

    public boolean isEnabled() {
        return enabled;
    }

    /** Primary driver-station line. The extra detail goes in publishVerboseTelemetry. */
    public void publishTelemetry(Telemetry telemetry) {
        telemetry.addData(
                "Turret",
                "%s → %s   aim %.1f°  goal %.1f°  err %+.1f°  pow %+.2f   offs %+.1f°/%+.1fcm   V-%s",
                source,
                targetName,
                aimDeg,
                goalDeg,
                errorDeg,
                power,
                aimOffsetDeg,
                lateralOffsetCm,
                enabled
                        ? "ON"
                        : "OFF");
        telemetry.addData("Feild half", fieldHalf());
    }

    /** Extra detail, only shown when TurretConfig.verboseTelemetry is on. */
    public void publishVerboseTelemetry(Telemetry telemetry) {
        telemetry.addData(
                "Turret ctrl",
                "ff %+.2fV  pid %+.2fV  setpoint %.1f° @ %.0f°/s  battery %.1fV%s",
                ffVolts,
                pidVolts,
                setpointDeg,
                setpointVelDegPerSec,
                batteryVoltage,
                atLimit
                        ? "  AT LIMIT"
                        : "");
        if (follower != null) {
            Pose pose = follower.pose();
            if (pose != null) {
                telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            }
        }
    }

    @Override
    public void close() {
        turretServo1.run(m -> m.setPower(0.0));
        turretServo2.run(m -> m.setPower(0.0));
    }

    /** Running average of the most recent |error| samples. */
    private static final class SettleWindow {
        private final double[] samples = new double[SETTLE_WINDOW_SAMPLES];
        private int index;
        private int count;

        void add(double value) {
            samples[index] = value;
            index = (index + 1) % samples.length;
            if (count < samples.length) {
                count++;
            }
        }

        double mean() {
            if (count == 0) {
                return 0.0;
            }
            double sum = 0.0;
            for (int i = 0; i < count; i++) {
                sum += samples[i];
            }
            return sum / count;
        }
    }
}
