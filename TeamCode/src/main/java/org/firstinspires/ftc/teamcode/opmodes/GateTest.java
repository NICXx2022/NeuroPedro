package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.subsystemCofigs.GateConfig;

/** D-pad sus / jos = +/- 0.05   D-pad dr / st = +/- 0.01. Noteaza pozitia de DESCHIS si de INCHIS. */
@TeleOp(name = "Test Gate", group = "Test")
public class GateTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo gate = hardwareMap.get(Servo.class, GateConfig.GATE_NAME);
        gate.setDirection(GateConfig.GATE_DIR);
        double pos = 0.5;

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed())    pos += 0.05;
            if (gamepad1.dpadDownWasPressed())  pos -= 0.05;
            if (gamepad1.dpadRightWasPressed()) pos += 0.01;
            if (gamepad1.dpadLeftWasPressed())  pos -= 0.01;
            pos = Math.max(0.0, Math.min(1.0, pos));
            gate.setPosition(pos);

            telemetry.addData("Servo", GateConfig.GATE_NAME);
            telemetry.addData("Pozitie", "%.2f", pos);
            telemetry.addLine("Noteaza pozitia cand e DESCHIS si cand e INCHIS");
            telemetry.update();
        }
    }
}