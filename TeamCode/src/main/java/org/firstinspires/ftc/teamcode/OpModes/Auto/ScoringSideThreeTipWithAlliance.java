package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

public abstract class ScoringSideThreeTipWithAlliance extends MainAuto {
    @Override
    protected Pose getStartingPose() {
        return poses.startScoringIntakeBack;
    }

    @Override
    public void setRoute() {
        addStep(AutoStates.waitForTip);
        addStep(AutoStates.shootPreload);
        addStep(AutoStates.leaveScoring);
        addStep(AutoStates.pickFromFlowerScoring);
        addStep(AutoStates.goToGardenShooting);
        addStep(AutoStates.pickFromFlowerAudience);
        addStep(AutoStates.goToShootAudience);
//        addStep(AutoStates.parkAudienceWhilePushing);
        addStep("PartnerPark", 5);
    }
}
