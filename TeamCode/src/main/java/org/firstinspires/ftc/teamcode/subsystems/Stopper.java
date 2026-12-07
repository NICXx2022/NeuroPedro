package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.GateConfig;

/** Stopper servo: inchis = blocheaza bilele, deschis = le lasa spre tureta. */
public class Stopper {
    private final Servo gate;
    private GateConfig.GateState state;
    public Stopper(HardwareMap hw) {
        this.gate = hw.get(Servo.class, GateConfig.GATE_NAME);
        gate.setDirection(GateConfig.GATE_DIR);

        this.state = GateConfig.GATE_STATES.get(GateConfig.DEFAULT_GATE_STATE);
    }
    private void updatePos() {
        gate.setPosition(state.pos());
    }
    public boolean isOpen() {
        return state.state() == GateConfig.GATE_STATE.OPEN;
    }
    public GateConfig.GATE_STATE getState()
    {
        return state.state();
    }
    public void switchState() {
        switch (state.state())
        {
            case CLOSED:
                state = GateConfig.GATE_STATES.get(GateConfig.GATE_STATE.OPEN);
                break;
            case OPEN:
                state = GateConfig.GATE_STATES.get(GateConfig.GATE_STATE.CLOSED);
                break;
            default:
                state = GateConfig.GATE_STATES.get(GateConfig.GATE_STATE.CLOSED);
        }
    }
    public void open() {
        state = GateConfig.GATE_STATES.get(GateConfig.GATE_STATE.OPEN);
    }
    public void close() {
        state = GateConfig.GATE_STATES.get(GateConfig.GATE_STATE.CLOSED);
    }

}