package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utility.PIDFController;

public class TurretOrientationController {
    DcMotor motor;
    PIDFController pidfController;

    double targetAngle; // RADIANS
    double currentAngle;
}
