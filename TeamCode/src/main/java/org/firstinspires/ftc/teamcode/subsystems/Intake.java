package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.IntakeConfig;

/** Intake: state machine OFF / INTAKING / EJECTING. */
public class Intake {
    public enum State { OFF, INTAKING, EJECTING }
    private final DcMotorSimple motor;
    private State state;

    public Intake(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, IntakeConfig.INTAKE_NAME);
        motor.setDirection(IntakeConfig.INTAKE_IN_DIR);
        this.state = State.OFF;
    }
    public void in() {
        state = State.INTAKING;
        motor.setPower(IntakeConfig.INTAKE_IN_POWER);
    }
    public void eject() {
        state = State.EJECTING;
        motor.setPower(IntakeConfig.INTAKE_OUT_POWER);
    }
    public void turnOff() {
        state = State.OFF;
        motor.setPower(0.0);
    }
    public State state() { return state; }
}
