package org.firstinspires.ftc.teamcode.OpModes.Tests;

import com.aaravlabs.synapse.ftc.SafeOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.Subsystems.Beambreak;

@TeleOp(name = "Bream Break Test Opmode", group = "Tests")
public class BeamBreakTest extends SafeOpMode {
    @Override
    protected void onSafeInit() {
        orchestrator.registerNode("beamBreak", new Beambreak(orchestrator,safeMap.device(DigitalChannel.class,"beamBreak")));
    }
    @Override
    protected void onSafeLoop(){
        telemetry.addData("pollen Count -> ", orchestrator.getLatestValue("beamBreak/Game Object Count",Integer.class).orElse(0));
        telemetry.update();
    }
}
