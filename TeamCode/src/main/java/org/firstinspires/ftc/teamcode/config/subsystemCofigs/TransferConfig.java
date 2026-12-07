package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.HashMap;
import java.util.Map;

public class TransferConfig {
    public static final String TRANSFER_NAME = "transfer";
    public static final DcMotorSimple.Direction TRANSFER_DIR = DcMotorSimple.Direction.REVERSE;
    public enum TRANSFER_STATE {
        IDLE,
        FEEDING,
        REVERSING
    }
    public static class TransferState {
        private final String name;
        private final TRANSFER_STATE state;
        private final double power;
        private TransferState(String name, TRANSFER_STATE state, double power) {
            this.name = name;
            this.state = state;
            this.power = power;
        }
        public String name() { return name; }
        public TRANSFER_STATE state() { return state; }
        public double power() { return power; }
    }
    public static Map<TRANSFER_STATE, TransferState> TRANSFER_STATES = new HashMap<>();
    static {
        TRANSFER_STATES.put(TRANSFER_STATE.IDLE, new TransferState("IDLE", TRANSFER_STATE.IDLE, 0.0));
        TRANSFER_STATES.put(TRANSFER_STATE.FEEDING, new TransferState("FEEDING", TRANSFER_STATE.FEEDING, 0.8));
        TRANSFER_STATES.put(TRANSFER_STATE.REVERSING, new TransferState("REVERSING", TRANSFER_STATE.REVERSING, -0.8));
    }
    public static final TRANSFER_STATE DEFAULT_TRANSFER_STATE = TRANSFER_STATE.IDLE;
}
