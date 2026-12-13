package org.firstinspires.ftc.teamcode.OpModes.Auto;
import com.aaravlabs.safepedropathing.math.Pose;

/**
 * This is a three tip alliance auto that stays on the "scoring side" and provides the alliance with two tips.
 */
public abstract class ThreeTipAllianceAuto extends MainAuto {

    @Override
    protected Pose getStartingPose() {
        return poses.startAudience;
    }

    @Override
    public void setRoute() {
        addStep(AutoStates.shootPreload);
        addStep(AutoStates.goToGarden);
        addStep(10);
        addStep(AutoStates.shoot);
        addStep(AutoStates.pickFromFlowerAudience);
        addStep(AutoStates.goToGardenShooting);
        addStep(AutoStates.parkScoring);
    }

}




