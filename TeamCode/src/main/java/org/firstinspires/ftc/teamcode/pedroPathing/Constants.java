package org.firstinspires.ftc.teamcode.pedroPathing;

import com.aaravlabs.safepedropathing.algorithm.Foresight;
import com.aaravlabs.safepedropathing.algorithm.ForesightConfig;
import com.aaravlabs.safepedropathing.controllers.Controller;
import com.aaravlabs.safepedropathing.follower.Follower;
import com.aaravlabs.safepedropathing.math.Matrix;
import com.aaravlabs.safepedropathing.math.Pose;
import com.aaravlabs.safepedropathing.math.Vector2D;
import com.aaravlabs.safepedropathing.revhub.drivetrains.Mecanum;
import com.aaravlabs.safepedropathing.revhub.drivetrains.MecanumConfig;
import com.aaravlabs.safepedropathing.revhub.localizers.PinpointConfig;
import com.aaravlabs.safepedropathing.revhub.localizers.PinpointLocalizer;
import com.aaravlabs.synapse.ftc.SafeHardwareMap;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
	public static final Pose startPose = new Pose(63.0, 9.0, Math.PI / 2.0);
		public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
			c.frontLeftName.set("frontLeft");
			c.frontRightName.set("frontRight");
			c.backLeftName.set("backLeft");
			c.backRightName.set("backRight");
			c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
			c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
			c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
			c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
			c.manualBrakeMode.set(true);
		});

		public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
			c.name.set("odoComp");
			c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
			c.xPodOffset.set(4.8128800880251905);
			c.yPodOffset.set(-4.90945981243464);
			c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
			c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
			c.globalDistanceUnit.set(DistanceUnit.INCH);
			c.offsetUnits.set(DistanceUnit.INCH);
		});

		public static ForesightConfig foresightConfig = new ForesightConfig(
				c -> {
					Controller primaryTranslationalForward = Controller.proportional(0.4408644564243657);
					Controller secondaryTranslationalForward = Controller.proportional(0.16288763653357);
					Controller primaryTranslationalLateral = Controller.proportional(0.8358857564107379);
					Controller secondaryTranslationalLateral = Controller.proportional(0.10883745171500165);

					c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
					c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

					c.coast.set(Controller.proportionalFeedforward(0.011438567331116522));
					c.brake.set(Controller.proportionalFeedforward(0.009722782231449043));

					c.headingFeedback.set(Controller.proportional(3.077590767059507));
					c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05800431196058725, 0.006751737135016531));

					c.linearBrakeCoefficients.set(Matrix.diag(0.11139548127973647, 0.05595103803140573));
					c.quadraticBrakeCoefficients.set(Matrix.diag(0.002158140114585134, 0.0021899792133502475));

					c.maxAchievableForwardVelocity.set(78.879168338873);
					c.maxAchievableStrafeVelocity.set(58.655291513483306);
					c.naturalForwardDeceleration.set(28.764801560253023);
					c.naturalStrafeDeceleration.set(74.6391005043808);
				}
		);

	public static Follower create(SafeHardwareMap h) {
		return new Follower(
				new PinpointLocalizer(h, localizerConfig),
				new Mecanum(h, drivetrainConfig),
				new Foresight(foresightConfig));
	}
}
