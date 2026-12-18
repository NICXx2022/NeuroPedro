package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.GateConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.ShooterGateConfig;
import org.firstinspires.ftc.teamcode.config.subsystemCofigs.IntakeArmConfig;


/**
 * Calibrare servo-uri. L1 / R1 = alege servo-ul. D-pad sus / jos = +/- 0.05, dr / st = +/- 0.01.
 * Un servo se misca abia dupa prima apasare pe D-pad (nu sare singur la pornire).
 */
@TeleOp(name = "Test Servo", group = "Test")
public class ServoTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        String[] names = { GateConfig.GATE_NAME, ShooterGateConfig.NAME, RobotConfig.FLOWER_RAMP, IntakeArmConfig.NAME };
        String[] what  = { "gate intake", "gate tureta", "rampa floare", "intake arm" };
        Servo[] servos = new Servo[names.length];
        double[] pos = new double[names.length];
        boolean[] moved = new boolean[names.length];
        for (int i = 0; i < names.length; i++) {
            servos[i] = hardwareMap.tryGet(Servo.class, names[i]);   // null daca nu e in configuratie
            pos[i] = 0.5;
        }
        int sel = 0;

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.leftBumperWasPressed())  sel = (sel + names.length - 1) % names.length;
            if (gamepad1.rightBumperWasPressed()) sel = (sel + 1) % names.length;

            double step = 0.0;
            if (gamepad1.dpadUpWasPressed())    step += 0.05;
            if (gamepad1.dpadDownWasPressed())  step -= 0.05;
            if (gamepad1.dpadRightWasPressed()) step += 0.01;
            if (gamepad1.dpadLeftWasPressed())  step -= 0.01;
            if (step != 0.0) {
                pos[sel] = Math.max(0.0, Math.min(1.0, pos[sel] + step));
                moved[sel] = true;
            }
            for (int i = 0; i < names.length; i++)
                if (servos[i] != null && moved[i]) servos[i].setPosition(pos[i]);

            for (int i = 0; i < names.length; i++) {
                telemetry.addData((i == sel ? ">> " : "   ") + what[i], "\"%s\"  %s  %.2f",
                        names[i], servos[i] == null ? "NU EXISTA IN CONFIG" : "ok", pos[i]);
            }
            telemetry.addLine("L1/R1 = alege   D-pad = misca   noteaza DESCHIS / INCHIS");
            telemetry.update();
        }
    }
}