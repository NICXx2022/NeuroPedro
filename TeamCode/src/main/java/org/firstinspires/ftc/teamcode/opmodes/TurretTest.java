package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.control.TurretOrientationController;

/**
 * Test tureta. X = porneste calibrarea; dupa calibrare:
 * D-pad stanga/dreapta = +-45 grade, D-pad sus = inapoi la 0.
 */
@TeleOp(name = "Test Tureta", group = "Test")
public class TurretTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        TurretOrientationController turret = new TurretOrientationController(hardwareMap);
        boolean running = false;
        double desired = 0.0;

        while (opModeInInit()) {
            telemetry.addData("Senzori", "stanga:%s  dreapta:%s",
                    turret.leftSensorSet() ? "DA" : "nu", turret.rightSensorSet() ? "DA" : "nu");
            telemetry.addLine("Porneste tureta cu fata aproximativ INAINTE.");
            telemetry.update();
        }

        while (opModeIsActive()) {
            if (gamepad1.crossWasPressed()) running = true;
            if (gamepad1.dpadLeftWasPressed())  desired += 45.0;
            if (gamepad1.dpadRightWasPressed()) desired -= 45.0;
            if (gamepad1.dpadUpWasPressed())    desired = 0.0;

            if (running) {
                turret.setDesiredAngle(desired);
                turret.update();
            }

            telemetry.addData("Stare", running ? turret.state() : "apasa X");
            telemetry.addData("Unghi", "%.1f°   tinta %.1f°   ceruta %.1f°",
                    turret.currentAngle(), turret.targetAngle(), desired);
            telemetry.addData("Senzori", "stanga:%s  dreapta:%s",
                    turret.leftSensorSet() ? "DA" : "nu", turret.rightSensorSet() ? "DA" : "nu");
            telemetry.update();
        }
    }
}