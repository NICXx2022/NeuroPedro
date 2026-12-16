package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.GateConfig;

/** Gate-ul de dupa intake: inchis = nu intra nimic, deschis = elementele intra spre transfer. */
public class Stopper {
    private final Servo gate;
    private GateConfig.GateState state;

    public Stopper(HardwareMap hw) {
        gate = hw.get(Servo.class, GateConfig.GATE_NAME);
        gate.setDirection(GateConfig.GATE_DIR);
        set(GateConfig.DEFAULT_GATE_STATE);
    }

    private void set(GateConfig.GATE_STATE s) {
        if (state != null && state.state() == s) return;   // trimite pozitia doar cand se schimba
        state = GateConfig.GATE_STATES.get(s);
        gate.setPosition(state.pos());
    }

    public void open()  { set(GateConfig.GATE_STATE.OPEN); }
    public void close() { set(GateConfig.GATE_STATE.CLOSED); }
    public void switchState() { if (isOpen()) close(); else open(); }

    public boolean isOpen()                 { return state.state() == GateConfig.GATE_STATE.OPEN; }
    public GateConfig.GATE_STATE getState() { return state.state(); }
}