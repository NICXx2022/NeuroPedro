package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.Servo;

/** Bratul de deasupra transferului: tinut jos ca sa elimine zona moarta. */
public class IntakeArmConfig {
    public static final String NAME = "intakeArm";           // TODO: numele real din configuratia hardware
    public static final Servo.Direction DIR = Servo.Direction.FORWARD;
    public static final double DOWN_POS = 0.37;
    public static final double UP_POS   = 0.5;
}