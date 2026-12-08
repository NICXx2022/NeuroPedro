package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TransferConfig;

/** Transfer: tragere (ShotController) > reverse > asistenta R2 > IDLE. Se decide in update(). */
public class Transfer {
    private final DcMotorSimple motor;
    private TransferConfig.TransferState state;

    private boolean feedRequested = false;
    private boolean reverseRequested = false;
    private boolean assistRequested = false;

    public Transfer(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, TransferConfig.TRANSFER_NAME);
        motor.setDirection(TransferConfig.TRANSFER_DIR);
        state = TransferConfig.TRANSFER_STATES.get(TransferConfig.DEFAULT_TRANSFER_STATE);
        motor.setPower(state.power());
    }

    public void setFeeding(boolean on)   { feedRequested = on; }
    public void setReversing(boolean on) { reverseRequested = on; }
    public void setAssist(boolean on)    { assistRequested = on; }

    public void update() {
        TransferConfig.TRANSFER_STATE next;
        if (feedRequested)         next = TransferConfig.TRANSFER_STATE.FEEDING;
        else if (reverseRequested) next = TransferConfig.TRANSFER_STATE.REVERSING;
        else if (assistRequested)  next = TransferConfig.TRANSFER_STATE.FEEDING;
        else                       next = TransferConfig.TRANSFER_STATE.IDLE;

        if (next != state.state()) {
            state = TransferConfig.TRANSFER_STATES.get(next);
            motor.setPower(state.power());
        }
    }

    public TransferConfig.TRANSFER_STATE getState() { return state.state(); }
    public String state() { return state.name(); }
    public boolean isFeeding()  { return state.state() == TransferConfig.TRANSFER_STATE.FEEDING; }
    public boolean isEjecting() { return state.state() == TransferConfig.TRANSFER_STATE.REVERSING; }
    public boolean isIdle()     { return state.state() == TransferConfig.TRANSFER_STATE.IDLE; }
}