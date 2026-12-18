package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.IntakeArmConfig;

/** Bratul de deasupra transferului. Se pune jos din constructor si ramane acolo. */
public class IntakeArm {
    private final Servo servo;
    private boolean down;

    public IntakeArm(HardwareMap hw) {
        servo = hw.get(Servo.class, IntakeArmConfig.NAME);
        servo.setDirection(IntakeArmConfig.DIR);
        down();
    }

    public void down() { servo.setPosition(IntakeArmConfig.DOWN_POS); down = true; }
    public void up()   { servo.setPosition(IntakeArmConfig.UP_POS);   down = false; }
    public boolean isDown() { return down; }
}