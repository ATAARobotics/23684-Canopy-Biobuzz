package org.firstinspires.ftc.teamcode.OpModes.Auto.States;

import com.aaravlabs.autonomy.AbstractState;

import org.firstinspires.ftc.teamcode.Subsystems.FlowerChopper;

public class FlowerChoperDownState extends AbstractState {

    AutoContext cx;
    FlowerChopper flowerChopper;
    boolean pos;
    public FlowerChoperDownState(AutoContext cx, FlowerChopper flowerChoper){
        this.cx = cx;
        this.flowerChopper = flowerChoper;
//        boolean pos = cx.orchestrator().getLatestValue("flowerChopper/position", Double.class).orElse(0.0) == FlowerChopper.OPEN_POSITION;
        pos = false;
        setEndCondition(()-> pos);
    }
    @Override
    public void loop() {
        flowerChopper.SetPosition(FlowerChopper.OPEN_POSITION);
        pos = true;
    }
}
