package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;

/**
 * Test localizare. Robot-centric, 50% viteza. X = pozitia devine (0, 0, 0).
 * Verifica: inainte => X creste, stanga => Y creste, rotire spre stanga => heading creste.
 */
@TeleOp(name = "Test Localizare", group = "Test")
public class LocalizationTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);
        boolean zeroed = false;

        while (opModeInInit()) {
            robot.localizer.update();
            // (0, 0, 0) se pune doar dupa ce Pinpoint-ul e READY, altfel se pierde
            if (!zeroed && robot.localizer.isAvailable()) {
                robot.localizer.setPose(new Pose(0.0, 0.0, 0.0));
                zeroed = true;
            }
            telemetry.addData("Pinpoint", robot.localizer.status());
            telemetry.addLine(zeroed ? "READY - poti misca robotul" : "NU misca robotul pana apare READY.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            if (gamepad1.crossWasPressed()) robot.localizer.setPose(new Pose(0.0, 0.0, 0.0));

            robot.follower.update();   // doar Pinpoint + drive, tureta si intake-ul nu se misca
            robot.follower.manual(new DrivePowers(
                    -gamepad1.left_stick_y * 0.5,    // inainte
                    -gamepad1.left_stick_x * 0.5,    // + = stanga (conventia Pedro)
                    -gamepad1.right_stick_x * 0.5)); // + = rotire spre stanga

            Pose p = robot.localizer.pose();
            telemetry.addData("Pinpoint", robot.localizer.status());
            telemetry.addData("X", "%.2f in", p.x());
            telemetry.addData("Y", "%.2f in", p.y());
            telemetry.addData("Heading", "%.1f°", Math.toDegrees(p.heading()));
            telemetry.addLine("X (cruce) = reset la 0");
            telemetry.update();
        }
    }
}