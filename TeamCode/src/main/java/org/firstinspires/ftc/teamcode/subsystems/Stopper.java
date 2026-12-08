package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.GateConfig;

/** Stopper servo: inchis = blocheaza bilele, deschis = le lasa spre tureta. */
public class Stopper {
    private final Servo gate;
    private GateConfig.GateState state;
    private double lastWrittenPos = Double.NaN;

    public Stopper(HardwareMap hw) {
        gate = hw.get(Servo.class, GateConfig.GATE_NAME);
        gate.setDirection(GateConfig.GATE_DIR);
        state = GateConfig.GATE_STATES.get(GateConfig.DEFAULT_GATE_STATE);
        update();
    }

    public void setOpen(boolean open) {
        state = GateConfig.GATE_STATES.get(open ? GateConfig.GATE_STATE.OPEN : GateConfig.GATE_STATE.CLOSED);
    }
    public void open()        { setOpen(true); }
    public void close()       { setOpen(false); }
    public void switchState() { setOpen(!isOpen()); }

    public boolean isOpen() { return state.state() == GateConfig.GATE_STATE.OPEN; }
    public GateConfig.GATE_STATE getState() { return state.state(); }
    public String state() { return state.name(); }

    public void update() {
        if (state.pos() != lastWrittenPos) {
            gate.setPosition(state.pos());
            lastWrittenPos = state.pos();
        }
    }
}