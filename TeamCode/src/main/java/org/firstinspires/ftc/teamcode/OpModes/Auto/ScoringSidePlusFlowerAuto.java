package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.aaravlabs.safepedropathing.math.Pose;

public abstract class ScoringSidePlusFlowerAuto extends MainAuto{

    @Override
    protected Pose getStartingPose() {
        return poses.startScoring;
    }

    @Override
    public void setRoute() {
        addStep(15);
        addStep(AutoStates.shootPreload);
        addStep(AutoStates.leaveScoring);
        addStep(AutoStates.pickFromFlowerScoring);
        addStep(AutoStates.shoot);
        addStep(AutoStates.parkScoring);
    }
}
