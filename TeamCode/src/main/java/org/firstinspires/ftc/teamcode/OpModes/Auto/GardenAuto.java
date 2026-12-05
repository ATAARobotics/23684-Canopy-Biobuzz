package org.firstinspires.ftc.teamcode.OpModes.Auto;
import com.aaravlabs.safepedropathing.math.Pose;

/**
 * This is specifically a "garden auto", which doesn't include assisting a weaker alliance member.
 * Starts from the garden, shoots the preload, grabs from the garden, moves to the other end, shoots again,
 * intakes from a flower, and then parks with the garden pollen.
 */
public abstract class GardenAuto extends MainAuto {

    @Override
    protected Pose getStartingPose() {
        return poses.parkingZoneAlliancePush;
    }

    @Override
    public void setRoute() {
        addStep(AutoStates.shootPreload);
        addStep(AutoStates.goToGardenShooting);
        addStep(AutoStates.pickFromFlowerScoring);
        addStep(AutoStates.parkScoring);
    }

}




