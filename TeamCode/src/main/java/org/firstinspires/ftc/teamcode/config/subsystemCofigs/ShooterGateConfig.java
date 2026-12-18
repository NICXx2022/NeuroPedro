package org.firstinspires.ftc.teamcode.config.subsystemCofigs;

import com.qualcomm.robotcore.hardware.Servo;

/** Gate-ul de dinaintea turetei: inchis = bilele stau, deschis = pot intra in flywheel. */
public class ShooterGateConfig {
    public static final String NAME = "gate";
    public static final Servo.Direction DIR = Servo.Direction.FORWARD;
    public static final double CLOSED_POS = 0.52;
    public static final double OPEN_POS   = 0.35;
}