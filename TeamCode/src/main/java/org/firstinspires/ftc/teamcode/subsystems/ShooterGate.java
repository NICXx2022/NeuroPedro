package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.ShooterGateConfig;

/** Gate-ul de dinaintea turetei. Porneste inchis. */
public class ShooterGate {
    private final Servo servo;
    private boolean open = false;

    public ShooterGate(HardwareMap hw) {
        servo = hw.get(Servo.class, ShooterGateConfig.NAME);
        servo.setDirection(ShooterGateConfig.DIR);
        servo.setPosition(ShooterGateConfig.CLOSED_POS);
    }

    public void open()  { if (!open) { open = true;  servo.setPosition(ShooterGateConfig.OPEN_POS); } }
    public void close() { if (open)  { open = false; servo.setPosition(ShooterGateConfig.CLOSED_POS); } }
    public void set(boolean on) { if (on) open(); else close(); }
    public boolean isOpen() { return open; }
}