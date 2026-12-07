package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.TurretOrientationConfig;

public class TurretOrientation {
    DcMotor motor;
    double targetAngle; // DEG
    double currentAngle;
    TurretOrientationConfig.TURRET_ORIENTATION_STATE state;
    public TurretOrientation(DcMotor motor) {
        this.motor = motor;
    }
    public void update() {

    }
}
