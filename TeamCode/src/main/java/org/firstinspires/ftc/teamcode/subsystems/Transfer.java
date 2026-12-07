package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TransferConfig;

/** Transfer (motorul care duce bilele spre flywheel): IDLE / FEEDING / REVERSING. FEEDING are prioritate. */
public class Transfer {
    private final DcMotorSimple motor;
    private TransferConfig.TransferState state;
    public Transfer(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, TransferConfig.TRANSFER_NAME);
        motor.setDirection(TransferConfig.TRANSFER_DIR);

        state = TransferConfig.TRANSFER_STATES.get(TransferConfig.DEFAULT_TRANSFER_STATE);
    }

    private void updateMotorPow() {
        motor.setPower(state.power());
    }
    private void setState(TransferConfig.TRANSFER_STATE state) {
        this.state = TransferConfig.TRANSFER_STATES.get(state);
        updateMotorPow();
    }
    public TransferConfig.TRANSFER_STATE getState() { return state.state(); }
    public boolean isFeeding() { return state.state() == TransferConfig.TRANSFER_STATE.FEEDING; }
    public boolean isEjecting() { return state.state() == TransferConfig.TRANSFER_STATE.REVERSING; }
    public boolean isIdle() { return state.state() == TransferConfig.TRANSFER_STATE.IDLE; }
    public void feed() { setState(TransferConfig.TRANSFER_STATE.FEEDING); }
    public void eject() { setState(TransferConfig.TRANSFER_STATE.REVERSING); }
    public void idle() { setState(TransferConfig.TRANSFER_STATE.IDLE); }
}
