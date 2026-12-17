package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.Servo;

import java.util.HashMap;
import java.util.Map;

public class GateConfig {
    public static final String GATE_NAME = "sorter ramp";
    public enum GATE_STATE {
        CLOSED,
        OPEN
    }
    public static class GateState {
        private final GATE_STATE state;
        private final double pos;
        private final String name;
        private GateState(GATE_STATE state, double pos, String name) {
            this.state = state;
            this.pos = pos;
            this.name = name;
        }
        public GATE_STATE state() { return state; }
        public double pos() { return pos; }
        public String name() { return name; }
    }
    public static Map<GATE_STATE, GateState> GATE_STATES = new HashMap<>();
    // TODO: fix gate positions
    static {
        GATE_STATES.put(GATE_STATE.CLOSED, new GateState(GATE_STATE.CLOSED, 0.62, "CLOSED"));
        GATE_STATES.put(GATE_STATE.OPEN, new GateState(GATE_STATE.OPEN, 0.49, "OPEN"));
    }

    public static final Servo.Direction GATE_DIR = Servo.Direction.FORWARD;
    public static final GATE_STATE DEFAULT_GATE_STATE = GATE_STATE.CLOSED;
}
