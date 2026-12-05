package org.firstinspires.ftc.teamcode.Subsystems;

import com.aaravlabs.synapse.Node;
import com.aaravlabs.synapse.Orchestrator;
import com.aaravlabs.synapse.annotation.RunPeriodically;
import com.aaravlabs.synapse.ftc.SafeDevice;
import com.qualcomm.robotcore.hardware.DigitalChannel;

public class BeamBrake extends Node {

    // Declare the beam brake sensor
    private SafeDevice <DigitalChannel> beamBrake;

    // Counter and state variables
    private int objectCount = 0;
    private boolean previousState = true; // True means unbroken (default)
    public BeamBrake(Orchestrator orchestrator, SafeDevice <DigitalChannel> beamBrake) {
        // Initialize the sensor from the hardware map
        // "beamBrake" must match the name configured on the Driver Station
        super(orchestrator);
        this.beamBrake = beamBrake;

        // Set the digital channel mode to INPUT to read data
        beamBrake.run(b -> b.setMode(DigitalChannel.Mode.INPUT));
    }


    @RunPeriodically(hz = 50)
    public void count() {
        // Read current sensor state:
        // true = beam unbroken, false = beam broken (object present)
        boolean currentState = beamBrake.raw().getState();
        boolean intakeRunningIn = orchestrator.getLatestValue("intake/power",Double.class).orElse(0.0) == Intake.BUMPER_POWER;
        boolean atRPM = orchestrator.getLatestValue("shooter/atRPM",Boolean.class).orElse(false);

        // Detect transition: state changes from true (unbroken) to false (broken)
        if (intakeRunningIn && previousState && !currentState) {
            objectCount++;
        }

        if(atRPM){
            objectCount = 0;
        }

        // Update the previous state for the next loop iteration
        previousState = currentState;
        orchestrator.publish("beamBrake/Game Object Count", objectCount);

    }
}